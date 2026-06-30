import socket
from datetime import datetime

PORT = 8888

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(("0.0.0.0", PORT))

print(f"Listening UDP on 0.0.0.0:{PORT}")
print("Waiting for ESP32 data...")

while True:
    data, addr = sock.recvfrom(4096)
    text = data.decode("utf-8", errors="ignore").strip()
    now = datetime.now().strftime("%H:%M:%S.%f")[:-3]
    print(f"[{now}] {addr[0]}:{addr[1]}  {text}")
