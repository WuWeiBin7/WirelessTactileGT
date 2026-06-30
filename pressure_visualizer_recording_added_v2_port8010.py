import csv
import json
import queue
import socket
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


# =========================
# UDP / HTTP 配置
# =========================
UDP_IP = "0.0.0.0"
UDP_PORT = 8888
HTTP_IP = "127.0.0.1"
HTTP_PORT = 8010
GLOVE_BOTTOM_IMAGE = "glove_bottom_layer_transparent.png"

# ESP32 输出格式: ADC25,ch1,ch2,...,ch25
NUM_CHANNELS = 25

# 如果按压后 ADC 变大，用 False；如果按压后 ADC 变小，用 True
INVERT_PRESSURE = False

# 自动校准前多少帧作为无压力基线
BASELINE_FRAMES = 50

# 压力增量平滑窗口
SMOOTH_WINDOW = 5

# 记录文件保存目录
RECORD_DIR = Path(__file__).resolve().parent / "records"


# 25 个点在 PNG 手套图上的位置，单位为百分比
POINT_POS = {
    1: (9.5, 35.6),
    2: (33.0, 84.3),
    3: (51.6, 92.1),
    4: (70.5, 85.0),
    5: (90.5, 72.1),
    6: (21.0, 25.0),
    7: (37.3, 69.2),
    8: (53.9, 76.5),
    9: (70.0, 71.0),
    10: (87.9, 58.0),
    11: (37.4, 17.2),
    12: (41.8, 53.8),
    13: (55.4, 59.2),
    14: (69.7, 57.3),
    15: (85.8, 47.9),
    16: (46.6, 11.5),
    17: (46.0, 38.6),
    18: (59.0, 42.4),
    19: (71.9, 39.9),
    20: (79.3, 35.5),
    21: (53.8, 18.4),
    22: (47.8, 28.7),
    23: (64.7, 7.4),
    24: (76.0, 10.6),
    25: (79.6, 23.1),
}

FINGERTIP_CHANNELS = {1, 2, 3, 4, 5}
FINGER_CHANNELS = {6, 7, 8, 9, 10, 11, 12, 13, 14, 15}


# =========================
# 全局数据缓存
# =========================
latest_adc = [0.0] * NUM_CHANNELS
latest_pressure = [0.0] * NUM_CHANNELS
baseline = None
baseline_buffer = []
history = deque(maxlen=SMOOTH_WINDOW)
last_packet_time = 0.0
lock = threading.Lock()
subscribers = set()

# =========================
# 记录功能状态
# =========================
record_lock = threading.Lock()
record_enabled = False
record_file = None
record_writer = None
record_path = None
record_count = 0
record_started_at = None


def timestamp_ms():
    """返回带毫秒的本地时间戳。"""
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def record_snapshot():
    """返回当前记录状态，供前端显示。"""
    with record_lock:
        return {
            "enabled": record_enabled,
            "count": record_count,
            "filename": record_path.name if record_path else None,
            "path": str(record_path) if record_path else None,
            "startedAt": record_started_at,
        }


def start_recording():
    """开始记录。从按下按钮之后收到的下一帧 UDP 数据开始写入 CSV。"""
    global record_enabled, record_file, record_writer, record_path, record_count, record_started_at

    with record_lock:
        if record_enabled:
            return {
                "enabled": record_enabled,
                "count": record_count,
                "filename": record_path.name if record_path else None,
                "path": str(record_path) if record_path else None,
                "startedAt": record_started_at,
            }

        RECORD_DIR.mkdir(parents=True, exist_ok=True)
        file_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        record_path = RECORD_DIR / f"pressure_record_{file_stamp}.csv"
        record_file = open(record_path, "w", newline="", encoding="utf-8-sig")
        record_writer = csv.writer(record_file)
        record_writer.writerow(["timestamp"] + [f"adc_{i}" for i in range(1, NUM_CHANNELS + 1)])
        record_file.flush()

        record_count = 0
        record_started_at = timestamp_ms()
        record_enabled = True

        print(f"Recording started: {record_path}")
        return {
            "enabled": record_enabled,
            "count": record_count,
            "filename": record_path.name,
            "path": str(record_path),
            "startedAt": record_started_at,
        }


def stop_recording():
    """暂停记录。停止继续写入 CSV，并关闭当前文件。"""
    global record_enabled, record_file, record_writer

    with record_lock:
        if record_file is not None:
            record_file.flush()
            record_file.close()

        record_enabled = False
        record_file = None
        record_writer = None

        if record_path:
            print(f"Recording stopped: {record_path} ({record_count} rows)")
        return {
            "enabled": record_enabled,
            "count": record_count,
            "filename": record_path.name if record_path else None,
            "path": str(record_path) if record_path else None,
            "startedAt": record_started_at,
        }


def record_adc_frame(adc):
    """把一帧 ADC 数据写入当前 CSV 表格。"""
    global record_count

    with record_lock:
        if not record_enabled or record_writer is None or record_file is None:
            return

        row = [timestamp_ms()] + [int(round(value)) for value in adc]
        record_writer.writerow(row)
        record_file.flush()
        record_count += 1


def parse_adc25_line(text):
    """解析 ESP32 发来的 ADC25 CSV 行。"""
    text = text.strip()
    if not text.startswith("ADC25"):
        return None

    parts = text.split(",")
    if len(parts) != NUM_CHANNELS + 1:
        print(f"Invalid ADC25 length: {len(parts)} -> {text}")
        return None

    try:
        return [float(x) for x in parts[1:]]
    except ValueError:
        return None


def calculate_pressure(adc):
    """把 ADC 转成相对自动基线的压力增量。"""
    global latest_pressure

    if baseline is None:
        pressure = [0.0] * NUM_CHANNELS
    elif INVERT_PRESSURE:
        pressure = [max(base - value, 0.0) for base, value in zip(baseline, adc)]
    else:
        pressure = [max(value - base, 0.0) for value, base in zip(adc, baseline)]

    history.append(pressure)
    latest_pressure = [sum(values) / len(values) for values in zip(*history)]
    return latest_pressure


def snapshot():
    with lock:
        adc = list(latest_adc)
        pressure = list(latest_pressure)
        calibrated = baseline is not None
        baseline_count = len(baseline_buffer)
        age = None if last_packet_time == 0 else max(0.0, time.time() - last_packet_time)

    max_pressure = max(pressure) if pressure else 0.0
    max_channel = pressure.index(max_pressure) + 1 if pressure else 1
    return {
        "adc": [int(v) for v in adc],
        "pressure": [float(v) for v in pressure],
        "maxPressure": max_pressure,
        "maxChannel": max_channel,
        "calibrated": calibrated,
        "baselineCount": baseline_count,
        "baselineFrames": BASELINE_FRAMES,
        "lastPacketAge": age,
        "timestamp": time.time(),
        "record": record_snapshot(),
    }


def broadcast(payload):
    stale = []
    for q in list(subscribers):
        try:
            q.put_nowait(payload)
        except queue.Full:
            stale.append(q)
    for q in stale:
        subscribers.discard(q)


def udp_receiver_thread():
    global latest_adc, baseline, last_packet_time

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((UDP_IP, UDP_PORT))

    print(f"Listening UDP on {UDP_IP}:{UDP_PORT}")
    print("Waiting for ESP32 ADC25 data...")

    while True:
        data, addr = sock.recvfrom(4096)
        text = data.decode("utf-8", errors="ignore").strip()
        adc = parse_adc25_line(text)
        if adc is None:
            continue

        with lock:
            latest_adc = list(adc)
            last_packet_time = time.time()

            if baseline is None:
                baseline_buffer.append(list(adc))
                if len(baseline_buffer) >= BASELINE_FRAMES:
                    baseline = [sum(values) / len(values) for values in zip(*baseline_buffer)]
                    print("Baseline calibrated:")
                    print([int(value) for value in baseline])

            calculate_pressure(adc)

        record_adc_frame(adc)
        broadcast(snapshot())
        print(f"{addr[0]}:{addr[1]}  {text}")


def heartbeat_thread():
    while True:
        time.sleep(0.5)
        broadcast(snapshot())


def channel_type(channel):
    if channel in FINGERTIP_CHANNELS:
        return "tip"
    if channel in FINGER_CHANNELS:
        return "finger"
    return "palm"


def sensor_markup():
    items = []
    for channel in range(1, NUM_CHANNELS + 1):
        x, y = POINT_POS[channel]
        items.append(
            f'<div class="sensor {channel_type(channel)}" id="sensor-{channel}" '
            f'style="left:{x:.1f}%; bottom:{y:.1f}%;">'
            f'<span class="reading" id="reading-{channel}">0</span>'
            f"</div>"
        )
    return "\n".join(items)


HTML_TEMPLATE = """<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>手套压力可视化界面 - 记录版V2</title>
  <style>
    * { box-sizing: border-box; }
    html, body { width: 100%; height: 100%; }
    body {
      margin: 0;
      overflow: hidden;
      color: #d9f2ff;
      font-family: "Microsoft YaHei", "PingFang SC", "Segoe UI", Arial, sans-serif;
      background:
        radial-gradient(circle at 50% 46%, rgba(0, 126, 255, .18), transparent 34%),
        linear-gradient(180deg, #04172e 0%, #031022 52%, #020913 100%);
    }
    .screen {
      position: relative;
      width: 100vw;
      height: 100vh;
      min-width: 1180px;
      min-height: 760px;
      padding: 258px 22px 58px;
      background-image:
        linear-gradient(rgba(24, 132, 255, .13) 1px, transparent 1px),
        linear-gradient(90deg, rgba(24, 132, 255, .13) 1px, transparent 1px);
      background-size: 34px 34px;
    }
    .top-frame {
      position: absolute;
      inset: 0 0 auto 0;
      height: 112px;
      display: grid;
      place-items: center;
      border-top: 2px solid #0c74df;
      background: linear-gradient(180deg, rgba(2, 19, 42, .96), rgba(2, 18, 38, .55), transparent);
      box-shadow: 0 0 28px rgba(0, 149, 255, .24);
    }
    h1 {
      margin: 0;
      font-size: 42px;
      letter-spacing: 4px;
      color: #eaf8ff;
      text-shadow: 0 0 8px #77cfff, 0 0 24px #1e83ff;
    }
    .subtitle {
      margin-top: 12px;
      text-align: center;
      font-size: 18px;
      font-weight: 800;
      color: #9edcff;
      text-shadow: 0 0 10px #189cff;
    }
    .clock {
      position: absolute;
      right: 28px;
      top: 74px;
      padding: 9px 16px;
      border: 1px solid #0874d8;
      border-radius: 6px;
      background: rgba(5, 33, 66, .78);
      color: #8fe7ff;
      font-variant-numeric: tabular-nums;
    }
    .tare-box {
      position: absolute;
      left: 28px;
      top: 74px;
      display: flex;
      align-items: center;
      gap: 10px;
    }
    .tare-button {
      height: 38px;
      padding: 0 22px;
      border: 1px solid #12b8ff;
      border-radius: 6px;
      background: linear-gradient(180deg, rgba(19, 139, 244, .9), rgba(5, 53, 112, .9));
      color: #effcff;
      font-size: 16px;
      font-weight: 900;
      cursor: pointer;
    }
    .record-button {
      border-color: #45ff9a;
      background: linear-gradient(180deg, rgba(31, 196, 105, .92), rgba(8, 91, 62, .92));
    }
    .record-pause-button {
      border-color: #ffd166;
      background: linear-gradient(180deg, rgba(242, 151, 45, .92), rgba(110, 61, 12, .92));
    }
    .tare-status, .record-status {
      min-width: 72px;
      color: #7ee8ff;
      font-size: 13px;
      font-weight: 800;
      white-space: nowrap;
    }
    .record-status {
      min-width: 210px;
      color: #a7ffd2;
    }
    .tip-charts {
      position: absolute;
      left: 22px;
      right: 22px;
      top: 112px;
      height: 126px;
      display: grid;
      grid-template-columns: repeat(5, 1fr);
      gap: 14px;
    }
    .tip-card {
      padding: 12px 14px 10px;
      border: 1px solid rgba(0, 126, 255, .58);
      background: linear-gradient(135deg, rgba(9, 56, 111, .84), rgba(2, 19, 45, .72));
      box-shadow: inset 0 0 24px rgba(0, 117, 255, .16), 0 0 16px rgba(0, 117, 255, .14);
      clip-path: polygon(0 8px, 8px 0, 100% 0, 100% calc(100% - 8px), calc(100% - 8px) 100%, 0 100%);
    }
    .tip-title {
      display: flex;
      justify-content: space-between;
      margin-bottom: 6px;
      color: #e8fbff;
      font-size: 14px;
      font-weight: 800;
    }
    .tip-value {
      color: #72ffaa;
      font-size: 18px;
      font-variant-numeric: tabular-nums;
    }
    .tip-chart { width: 100%; height: 76px; display: block; }
    .layout {
      position: relative;
      display: grid;
      grid-template-columns: 300px minmax(480px, 1fr) 300px;
      gap: 22px;
      height: 100%;
    }
    .side {
      display: grid;
      gap: 16px;
      align-content: start;
    }
    .panel {
      padding: 18px;
      border: 1px solid #0867c4;
      background: linear-gradient(135deg, rgba(9, 56, 111, .92), rgba(2, 19, 45, .78));
      box-shadow: inset 0 0 28px rgba(0, 117, 255, .18), 0 0 20px rgba(0, 117, 255, .18);
      clip-path: polygon(0 10px, 10px 0, 100% 0, 100% calc(100% - 10px), calc(100% - 10px) 100%, 0 100%);
    }
    .panel h2 {
      margin: 0 0 18px;
      font-size: 18px;
      color: #e6f8ff;
      text-shadow: 0 0 8px #29a8ff;
    }
    .overview {
      display: grid;
      grid-template-columns: 116px 1fr;
      align-items: center;
      gap: 14px;
    }
    .donut {
      position: relative;
      width: 116px;
      height: 116px;
      border-radius: 50%;
      background: conic-gradient(#ff586b 0 var(--high, 0%), #2e91ff var(--high, 0%) calc(var(--high, 0%) + var(--mid, 0%)), #4fe28d 0);
      box-shadow: 0 0 24px rgba(34, 151, 255, .35);
    }
    .donut::after {
      content: "";
      position: absolute;
      inset: 19px;
      border-radius: 50%;
      background: #061b35;
    }
    .donut-label {
      position: absolute;
      inset: 0;
      z-index: 1;
      display: grid;
      place-items: center;
      text-align: center;
      font-size: 13px;
      color: #cfeeff;
    }
    .donut-label strong {
      display: block;
      font-size: 25px;
      color: #fff;
      font-weight: 500;
      font-variant-numeric: tabular-nums;
    }
    .legend, .data-list {
      display: grid;
      gap: 10px;
      font-size: 14px;
      color: #c9e5f8;
    }
    .legend-row, .data-row {
      display: flex;
      justify-content: space-between;
      gap: 12px;
      min-height: 24px;
      border-bottom: 1px solid rgba(65, 150, 240, .16);
    }
    .dot {
      width: 10px;
      height: 10px;
      border-radius: 50%;
      display: inline-block;
      margin-right: 8px;
      box-shadow: 0 0 10px currentColor;
    }
    .red { color: #ff586b; }
    .blue { color: #2e91ff; }
    .green { color: #4fe28d; }
    .value {
      color: #f2fbff;
      font-size: 20px;
      font-variant-numeric: tabular-nums;
    }
    .stage-wrap {
      position: relative;
      display: grid;
      place-items: center;
      overflow: hidden;
      border-left: 1px solid rgba(0, 124, 255, .12);
      border-right: 1px solid rgba(0, 124, 255, .12);
    }
    .stage {
      position: relative;
      width: min(52vw, 630px);
      height: min(78vh, 760px);
    }
    .glow-field {
      position: absolute;
      inset: 4% 0 0;
      background: radial-gradient(ellipse at 52% 48%, rgba(24, 149, 255, .22), transparent 62%);
      filter: blur(8px);
    }
    .glove-space {
      position: absolute;
      left: 50%;
      top: 45%;
      width: 100%;
      max-height: 100%;
      aspect-ratio: 1575 / 1600;
      transform: translate(-50%, -50%);
    }
    .glove-bottom {
      position: absolute;
      inset: 0;
      width: 100%;
      height: 100%;
      object-fit: contain;
      filter: drop-shadow(0 0 8px rgba(0, 214, 255, .80)) drop-shadow(0 0 24px rgba(0, 126, 255, .38));
      pointer-events: none;
    }
    .sensor-layer {
      position: absolute;
      inset: 0;
      pointer-events: none;
    }
    .sensor {
      position: absolute;
      width: 58px;
      height: 58px;
      transform: translate(-50%, 50%) scale(var(--scale, 1));
      border-radius: 50%;
      display: grid;
      place-items: center;
      color: #fff;
      --color: rgb(120,210,255);
      background:
        radial-gradient(circle at 32% 25%, rgba(255,255,255,.92) 0 8%, transparent 9%),
        linear-gradient(160deg, rgba(255,255,255,.22), transparent 42%),
        radial-gradient(circle at 50% 58%, var(--color), #071d44 122%);
      border: 3px solid rgba(232, 250, 255, .96);
      box-shadow:
        0 0 calc(12px + var(--heat, 0) * 22px) var(--color),
        0 0 calc(30px + var(--heat, 0) * 42px) color-mix(in srgb, var(--color) 46%, transparent),
        inset 0 -9px 14px rgba(0, 12, 34, .34),
        inset 0 2px 8px rgba(255,255,255,.36);
      transition: transform .12s ease-out, box-shadow .12s ease-out, background .12s ease-out;
    }
    .reading {
      font-weight: 900;
      font-size: 16px;
      color: #ffffff;
      text-shadow: 0 0 4px #00152e, 0 0 9px var(--color), 0 2px 5px rgba(0,0,0,.75);
      font-variant-numeric: tabular-nums;
    }
    .shield {
      width: 112px;
      height: 112px;
      margin: 6px auto 18px;
      display: grid;
      place-items: center;
      color: #5eeaff;
      font-size: 58px;
      text-shadow: 0 0 20px #26cfff;
    }
    .bottom-bar {
      position: absolute;
      left: 22px;
      right: 22px;
      bottom: 14px;
      height: 38px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      padding: 0 28px;
      border: 1px solid rgba(0, 126, 255, .55);
      background: linear-gradient(90deg, rgba(4, 42, 83, .82), rgba(1, 18, 39, .88), rgba(4, 42, 83, .82));
      color: #55caff;
      font-size: 14px;
      font-variant-numeric: tabular-nums;
    }
  </style>
</head>
<body>
  <main class="screen">
    <header class="top-frame">
      <div>
        <h1>手套压力可视化界面</h1>
        <div class="subtitle">记录版 V2 · 实时传感点状态监测</div>
      </div>
      <div class="tare-box">
        <button class="tare-button" id="tareButton" type="button">去皮</button>
        <span class="tare-status" id="tareStatus">未去皮</span>
        <button class="tare-button record-button" id="recordStartButton" type="button">记录</button>
        <button class="tare-button record-pause-button" id="recordStopButton" type="button">记录暂停</button>
        <span class="record-status" id="recordStatus">未记录</span>
      </div>
      <div class="clock" id="clock">--</div>
    </header>

    <section class="tip-charts" aria-label="五个指尖触觉信号">
      <div class="tip-card"><div class="tip-title"><span>指尖 1</span><b class="tip-value" id="tipValue1">0.0</b></div><svg class="tip-chart" viewBox="0 0 240 76" preserveAspectRatio="none"><path d="M0 18 H240 M0 38 H240 M0 58 H240" stroke="#1b5f9f" stroke-width="1" opacity=".65"/><polyline id="tipLine1" fill="none" stroke="#ff5068" stroke-width="3" points="0,60 240,60"/></svg></div>
      <div class="tip-card"><div class="tip-title"><span>指尖 2</span><b class="tip-value" id="tipValue2">0.0</b></div><svg class="tip-chart" viewBox="0 0 240 76" preserveAspectRatio="none"><path d="M0 18 H240 M0 38 H240 M0 58 H240" stroke="#1b5f9f" stroke-width="1" opacity=".65"/><polyline id="tipLine2" fill="none" stroke="#ff5068" stroke-width="3" points="0,60 240,60"/></svg></div>
      <div class="tip-card"><div class="tip-title"><span>指尖 3</span><b class="tip-value" id="tipValue3">0.0</b></div><svg class="tip-chart" viewBox="0 0 240 76" preserveAspectRatio="none"><path d="M0 18 H240 M0 38 H240 M0 58 H240" stroke="#1b5f9f" stroke-width="1" opacity=".65"/><polyline id="tipLine3" fill="none" stroke="#ff5068" stroke-width="3" points="0,60 240,60"/></svg></div>
      <div class="tip-card"><div class="tip-title"><span>指尖 4</span><b class="tip-value" id="tipValue4">0.0</b></div><svg class="tip-chart" viewBox="0 0 240 76" preserveAspectRatio="none"><path d="M0 18 H240 M0 38 H240 M0 58 H240" stroke="#1b5f9f" stroke-width="1" opacity=".65"/><polyline id="tipLine4" fill="none" stroke="#ff5068" stroke-width="3" points="0,60 240,60"/></svg></div>
      <div class="tip-card"><div class="tip-title"><span>指尖 5</span><b class="tip-value" id="tipValue5">0.0</b></div><svg class="tip-chart" viewBox="0 0 240 76" preserveAspectRatio="none"><path d="M0 18 H240 M0 38 H240 M0 58 H240" stroke="#1b5f9f" stroke-width="1" opacity=".65"/><polyline id="tipLine5" fill="none" stroke="#ff5068" stroke-width="3" points="0,60 240,60"/></svg></div>
    </section>

    <section class="layout">
      <aside class="side">
        <div class="panel">
          <h2>压力分布概览</h2>
          <div class="overview">
            <div class="donut" id="donut"><div class="donut-label">平均增量<strong id="avgPressure">--</strong>ADC</div></div>
            <div class="legend">
              <div class="legend-row"><span><i class="dot red"></i>高增量 (≥700)</span><b id="highPct">0%</b></div>
              <div class="legend-row"><span><i class="dot blue"></i>中增量 (200-699)</span><b id="midPct">0%</b></div>
              <div class="legend-row"><span><i class="dot green"></i>低增量 (&lt;200)</span><b id="lowPct">0%</b></div>
            </div>
          </div>
        </div>
        <div class="panel">
          <h2>传感器统计</h2>
          <div class="data-list">
            <div class="data-row"><span>传感点总数</span><b class="value">25</b></div>
            <div class="data-row"><span>当前在线</span><b class="value" id="onlineCount">0</b></div>
            <div class="data-row"><span>异常点数</span><b class="value" id="badCount">0</b></div>
            <div class="data-row"><span>平均增量</span><b class="value"><span id="avg2">--</span> ADC</b></div>
            <div class="data-row"><span>最大增量</span><b class="value"><span id="max2">--</span> ADC</b></div>
            <div class="data-row"><span>最小增量</span><b class="value"><span id="min2">--</span> ADC</b></div>
          </div>
        </div>
      </aside>

      <section class="stage-wrap">
        <div class="stage">
          <div class="glow-field"></div>
          <div class="glove-space">
            <img class="glove-bottom" src="/__IMAGE__" alt="" aria-hidden="true" />
            <div class="sensor-layer">__SENSORS__</div>
          </div>
        </div>
      </section>

      <aside class="side">
        <div class="panel">
          <h2>设备状态</h2>
          <div class="shield">✓</div>
          <div class="data-list">
            <div class="data-row"><span>设备连接</span><b class="green" id="deviceState">等待</b></div>
            <div class="data-row"><span>传感器状态</span><b class="green" id="sensorState">等待</b></div>
            <div class="data-row"><span>数据采集</span><b class="green" id="collectState">等待</b></div>
            <div class="data-row"><span>系统状态</span><b class="green">正常</b></div>
            <div class="data-row"><span>电量状态</span><b class="value">85%</b></div>
          </div>
        </div>
        <div class="panel">
          <h2>UDP连接状态</h2>
          <div class="data-list">
            <div class="data-row"><span>协议</span><b>UDP</b></div>
            <div class="data-row"><span>本地端口</span><b>__UDP_PORT__</b></div>
            <div class="data-row"><span>连接状态</span><b class="green" id="udpState">等待数据</b></div>
            <div class="data-row"><span>丢包率</span><b>0.00%</b></div>
            <div class="data-row"><span>延迟</span><b id="latency">--</b></div>
            <div class="data-row"><span>接收速率</span><b id="rate">--</b></div>
          </div>
        </div>
      </aside>
    </section>

    <footer class="bottom-bar">
      <span>系统运行时间：<b id="runtime">00:00:00</b></span>
      <span>数据更新时间：<b id="updateTime">--</b></span>
      <span>版本号：v1.0.0</span>
    </footer>
  </main>

  <script>
    const sensors = Array.from({ length: 25 }, (_, i) => {
      const node = document.getElementById(`sensor-${i + 1}`);
      const reading = document.getElementById(`reading-${i + 1}`);
      return { node, reading };
    });
    const ids = name => document.getElementById(name);
    const tipSeries = Array.from({ length: 5 }, () => Array(60).fill(0));
    const TIP_CHART_MIN_RANGE = 20;
    const FORCE_YELLOW_ADC = 200;
    const FORCE_RED_ADC = 700;
    const startedAt = Date.now();
    let latestAdc = null;
    let tareBaseline = null;
    let lastPacketAt = 0;

    async function callRecordApi(path) {
      try {
        const response = await fetch(path, { cache: "no-store" });
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        return await response.json();
      } catch (err) {
        ids("recordStatus").textContent = "记录接口异常";
        console.error(err);
        return null;
      }
    }
    function updateRecordStatus(record) {
      if (!record) return;
      const count = Number(record.count || 0);
      const name = record.filename || "未创建文件";
      ids("recordStatus").textContent = record.enabled
        ? `记录中：${count} 行`
        : (count > 0 ? `已暂停：${count} 行 / ${name}` : "未记录");
      ids("recordStartButton").disabled = !!record.enabled;
      ids("recordStopButton").disabled = !record.enabled;
      ids("recordStartButton").style.opacity = record.enabled ? ".55" : "1";
      ids("recordStopButton").style.opacity = record.enabled ? "1" : ".55";
    }

    function fmtTime(d = new Date()) {
      const p = n => String(n).padStart(2, "0");
      return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
    }
    function displayForceColor(value) {
      const v = Math.max(0, Number(value || 0));
      if (v < FORCE_YELLOW_ADC) {
        const t = v / FORCE_YELLOW_ADC;
        const r = Math.round(120 + (255 - 120) * t);
        const g = Math.round(210 + (238 - 210) * t);
        const b = Math.round(255 + (0 - 255) * t);
        return `rgb(${r}, ${g}, ${b})`;
      }
      const t = Math.min(1, (v - FORCE_YELLOW_ADC) / (FORCE_RED_ADC - FORCE_YELLOW_ADC));
      const r = 255;
      const g = Math.round(238 + (38 - 238) * t);
      const b = Math.round(0 + (46 - 0) * t);
      return `rgb(${r}, ${g}, ${b})`;
    }
    function updateTipCharts(pressure) {
      const maxY = Math.max(TIP_CHART_MIN_RANGE, ...tipSeries.flat(), ...pressure.slice(0, 5));
      for (let i = 0; i < 5; i++) {
        const value = Number(pressure[i] || 0);
        const series = tipSeries[i];
        series.push(value);
        series.splice(0, Math.max(0, series.length - 60));
        const points = series.map((v, index) => {
          const x = index * (240 / (series.length - 1));
          const y = 68 - Math.max(0, Math.min(1, v / maxY)) * 58;
          return `${x.toFixed(1)},${y.toFixed(1)}`;
        }).join(" ");
        ids(`tipLine${i + 1}`).setAttribute("points", points);
        ids(`tipValue${i + 1}`).textContent = value.toFixed(1);
      }
    }
    function resetTipCharts() {
      tipSeries.forEach(series => series.splice(0, series.length, ...Array(60).fill(0)));
      updateTipCharts([0, 0, 0, 0, 0]);
    }
    ids("tareButton").addEventListener("click", () => {
      if (!latestAdc) {
        ids("tareStatus").textContent = "无数据";
        return;
      }
      tareBaseline = [...latestAdc];
      ids("tareStatus").textContent = "已去皮";
      resetTipCharts();
    });
    ids("recordStartButton").addEventListener("click", async () => {
      const record = await callRecordApi("/api/record/start");
      updateRecordStatus(record);
    });
    ids("recordStopButton").addEventListener("click", async () => {
      const record = await callRecordApi("/api/record/stop");
      updateRecordStatus(record);
    });
    callRecordApi("/api/record/status").then(updateRecordStatus);
    function applyPayload(data) {
      const adc = data.adc.map(Number);
      latestAdc = adc;
      updateRecordStatus(data.record);
      const backendPressure = data.pressure.map(Number);
      const pressure = tareBaseline ? adc.map((value, index) => Math.max(0, value - tareBaseline[index])) : backendPressure;
      const valid = pressure.filter(v => v >= 0);
      const avg = valid.length ? valid.reduce((a, b) => a + b, 0) / valid.length : 0;
      const min = valid.length ? Math.min(...valid) : 0;
      const max = valid.length ? Math.max(...valid) : 0;
      const high = valid.filter(v => v >= FORCE_RED_ADC).length;
      const mid = valid.filter(v => v >= FORCE_YELLOW_ADC && v < FORCE_RED_ADC).length;
      const low = valid.filter(v => v < FORCE_YELLOW_ADC).length;
      const denom = Math.max(valid.length, 1);
      sensors.forEach((sensor, index) => {
        const value = pressure[index] || 0;
        const heat = Math.max(0, Math.min(1, value / FORCE_RED_ADC));
        sensor.reading.textContent = String(Math.round(value));
        sensor.node.style.setProperty("--heat", heat.toFixed(3));
        sensor.node.style.setProperty("--color", displayForceColor(value));
        sensor.node.style.setProperty("--scale", (1 + heat * .12).toFixed(3));
      });
      ids("avgPressure").textContent = avg.toFixed(1);
      ids("avg2").textContent = avg.toFixed(1);
      ids("max2").textContent = max.toFixed(1);
      ids("min2").textContent = min.toFixed(1);
      ids("onlineCount").textContent = adc.filter(v => v > 0).length;
      ids("badCount").textContent = String(25 - adc.filter(v => v > 0).length);
      ids("highPct").textContent = `${Math.round(high / denom * 100)}%`;
      ids("midPct").textContent = `${Math.round(mid / denom * 100)}%`;
      ids("lowPct").textContent = `${Math.round(low / denom * 100)}%`;
      ids("donut").style.setProperty("--high", `${Math.round(high / denom * 100)}%`);
      ids("donut").style.setProperty("--mid", `${Math.round(mid / denom * 100)}%`);
      const hasPacket = data.lastPacketAge != null;
      ids("deviceState").textContent = hasPacket ? "正常" : "等待";
      ids("sensorState").textContent = data.calibrated ? "正常" : (hasPacket ? "校准中" : "等待");
      ids("collectState").textContent = hasPacket ? "正常" : "等待";
      ids("udpState").textContent = hasPacket ? "已连接" : "等待数据";
      ids("latency").textContent = hasPacket ? `${Math.round(data.lastPacketAge * 1000)} ms` : "--";
      ids("updateTime").textContent = fmtTime();
      ids("rate").textContent = hasPacket ? "25 Hz" : "--";
      lastPacketAt = hasPacket ? Date.now() : lastPacketAt;
      updateTipCharts(pressure);
    }
    function connect() {
      const source = new EventSource("/events");
      source.onmessage = event => applyPayload(JSON.parse(event.data));
      source.onerror = () => { ids("udpState").textContent = "重连中"; };
    }
    setInterval(() => {
      const run = Math.floor((Date.now() - startedAt) / 1000);
      ids("clock").textContent = fmtTime();
      ids("runtime").textContent = `${String(Math.floor(run / 3600)).padStart(2, "0")}:${String(Math.floor(run % 3600 / 60)).padStart(2, "0")}:${String(run % 60).padStart(2, "0")}`;
      if (!lastPacketAt || Date.now() - lastPacketAt > 1800) {
        sensors.forEach(sensor => {
          sensor.reading.textContent = "0";
          sensor.node.style.setProperty("--heat", "0");
          sensor.node.style.setProperty("--color", displayForceColor(0));
          sensor.node.style.setProperty("--scale", "1");
        });
      }
    }, 250);
    connect();
  </script>
</body>
</html>
"""


HTML = (
    HTML_TEMPLATE
    .replace("__SENSORS__", sensor_markup())
    .replace("__IMAGE__", GLOVE_BOTTOM_IMAGE)
    .replace("__UDP_PORT__", str(UDP_PORT))
)


class PressureHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        print(f"[HTTP] {self.address_string()} - {fmt % args}")

    def send_text(self, body, content_type, status=200):
        data = body.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def send_file(self, file_path, content_type):
        try:
            with open(file_path, "rb") as file:
                data = file.read()
        except OSError:
            self.send_text("Not Found", "text/plain; charset=utf-8", status=404)
            return

        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_text(HTML, "text/html; charset=utf-8")
            return

        if self.path == f"/{GLOVE_BOTTOM_IMAGE}":
            self.send_file(GLOVE_BOTTOM_IMAGE, "image/png")
            return

        if self.path == "/api/state":
            self.send_text(json.dumps(snapshot(), ensure_ascii=False), "application/json; charset=utf-8")
            return

        if self.path == "/api/record/start":
            self.send_text(json.dumps(start_recording(), ensure_ascii=False), "application/json; charset=utf-8")
            return

        if self.path == "/api/record/stop":
            self.send_text(json.dumps(stop_recording(), ensure_ascii=False), "application/json; charset=utf-8")
            return

        if self.path == "/api/record/status":
            self.send_text(json.dumps(record_snapshot(), ensure_ascii=False), "application/json; charset=utf-8")
            return

        if self.path == "/events":
            q = queue.Queue(maxsize=10)
            subscribers.add(q)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                self.wfile.write(f"data: {json.dumps(snapshot(), ensure_ascii=False)}\n\n".encode("utf-8"))
                self.wfile.flush()
                while True:
                    payload = q.get(timeout=15)
                    self.wfile.write(f"data: {json.dumps(payload, ensure_ascii=False)}\n\n".encode("utf-8"))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass
            finally:
                subscribers.discard(q)
            return

        self.send_text("Not Found", "text/plain; charset=utf-8", status=404)


def main():
    print("========== RECORD DEBUG ==========")
    print(f"Running file: {Path(__file__).resolve()}")
    print(f"Record dir:   {RECORD_DIR}")
    print("==================================")

    threading.Thread(target=udp_receiver_thread, daemon=True).start()
    threading.Thread(target=heartbeat_thread, daemon=True).start()

    server = ThreadingHTTPServer((HTTP_IP, HTTP_PORT), PressureHandler)
    print(f"Open http://{HTTP_IP}:{HTTP_PORT}")
    print(f"Web page receives live ADC25 data from UDP {UDP_IP}:{UDP_PORT}")
    server.serve_forever()


if __name__ == "__main__":
    main()
