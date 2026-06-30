#include <stdio.h>
#include <memory>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"

#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"
#include "usb/vcp_ch34x.hpp"

static const char *TAG = "GLOVE_CH340";

// ===== WiFi / UDP settings =====
// 改这里：填你的 WiFi 名字和密码。
#define WIFI_SSID      "Sheeppark"
#define WIFI_PASSWORD  "lyy180972"

// 推荐先用广播，不需要知道电脑 IP。电脑端 UDP 监听 8888 即可。
// 如果广播收不到，再改成电脑 IP，比如 "192.168.1.23"。
#define UDP_TARGET_IP  "255.255.255.255"
#define UDP_TARGET_PORT 8888

static EventGroupHandle_t s_wifi_event_group;
static const int WIFI_CONNECTED_BIT = BIT0;
static int s_udp_sock = -1;
static struct sockaddr_in s_udp_dest = {};

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGW(TAG, "WiFi disconnected, reconnecting...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi connected, IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init_sta(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(ret);
    }

    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {};
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid));
    strncpy((char *)wifi_config.sta.password, WIFI_PASSWORD, sizeof(wifi_config.sta.password));
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));  // 关闭省电，降低 UDP 延迟
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Connecting WiFi SSID: %s", WIFI_SSID);
    xEventGroupWaitBits(s_wifi_event_group,
                        WIFI_CONNECTED_BIT,
                        pdFALSE,
                        pdTRUE,
                        portMAX_DELAY);
}

static void udp_init_sender(void)
{
    s_udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_udp_sock < 0) {
        ESP_LOGE(TAG, "UDP socket create failed");
        return;
    }

    int broadcast_enable = 1;
    setsockopt(s_udp_sock, SOL_SOCKET, SO_BROADCAST,
               &broadcast_enable, sizeof(broadcast_enable));

    memset(&s_udp_dest, 0, sizeof(s_udp_dest));
    s_udp_dest.sin_family = AF_INET;
    s_udp_dest.sin_port = htons(UDP_TARGET_PORT);
    inet_pton(AF_INET, UDP_TARGET_IP, &s_udp_dest.sin_addr);

    ESP_LOGI(TAG, "UDP target: %s:%d", UDP_TARGET_IP, UDP_TARGET_PORT);
}

static void udp_send_text(const char *text)
{
    if (s_udp_sock < 0 || text == NULL) {
        return;
    }
    sendto(s_udp_sock,
           text,
           strlen(text),
           0,
           (struct sockaddr *)&s_udp_dest,
           sizeof(s_udp_dest));
}


static uint8_t START_CMD[] = {
    0xAA, 0x01, 0x00, 0x00,
    0x00, 0x00, 0x00, 0xFF
};

static void usb_lib_task(void *arg)
{
    while (true) {
        uint32_t event_flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
    }
}


static uint16_t g_adc[25] = {0};
static bool g_seen[4] = {false, false, false, false};
static uint8_t g_rx_buf[256];
static size_t g_rx_len = 0;

static void reset_packet_state(void)
{
    for (int i = 0; i < 4; i++) {
        g_seen[i] = false;
    }
}

static void output_adc_values(void)
{
    // UDP/串口统一输出一行 CSV：
    // ADC25,ch1,ch2,...,ch25
    char line[256];
    int n = snprintf(line, sizeof(line), "ADC25");
    for (int i = 0; i < 25 && n > 0 && n < (int)sizeof(line); i++) {
        n += snprintf(line + n, sizeof(line) - n, ",%u", (unsigned)g_adc[i]);
    }
    if (n > 0 && n < (int)sizeof(line)) {
        snprintf(line + n, sizeof(line) - n, "\n");
    } else {
        line[sizeof(line) - 2] = '\n';
        line[sizeof(line) - 1] = '\0';
    }

    // 发给电脑 / Unity / Python
    udp_send_text(line);

    // 同时保留串口打印，方便你调试
    printf("%s", line);
}

static void parse_19byte_frame(const uint8_t *f)
{
    if (f[0] != 0x24 || f[18] != 0xFF) {
        return;
    }

    uint8_t seq = f[1];
    int start_ch = -1;
    int seen_idx = -1;
    int count = 8;

    if (seq == 0x00) {
        start_ch = 0;     // channel 1~8
        seen_idx = 0;
        reset_packet_state();
    } else if (seq == 0x08) {
        start_ch = 8;     // channel 9~16
        seen_idx = 1;
    } else if (seq == 0x10) {
        start_ch = 16;    // channel 17~24
        seen_idx = 2;
    } else if (seq == 0x18) {
        start_ch = 24;    // channel 25
        seen_idx = 3;
        count = 1;
    } else {
        printf("Unknown frame seq: 0x%02X\n", seq);
        return;
    }

    for (int i = 0; i < count; i++) {
        uint8_t high = f[2 + i * 2];
        uint8_t low = f[3 + i * 2];
        g_adc[start_ch + i] = ((uint16_t)high << 8) | low;
    }
    g_seen[seen_idx] = true;

    if (seq == 0x18 && g_seen[0] && g_seen[1] && g_seen[2] && g_seen[3]) {
        output_adc_values();
    }
}

static void feed_rx_bytes(const uint8_t *data, size_t data_len)
{
    for (size_t i = 0; i < data_len; i++) {
        if (g_rx_len >= sizeof(g_rx_buf)) {
            g_rx_len = 0;
        }
        g_rx_buf[g_rx_len++] = data[i];

        while (g_rx_len >= 19) {
            // Find frame head 0x24. Drop bytes before it.
            size_t head = 0;
            while (head < g_rx_len && g_rx_buf[head] != 0x24) {
                head++;
            }
            if (head > 0) {
                memmove(g_rx_buf, g_rx_buf + head, g_rx_len - head);
                g_rx_len -= head;
            }
            if (g_rx_len < 19) {
                break;
            }

            // Full protocol frame: 0x24 + seq + 16 data bytes + 0xFF
            if (g_rx_buf[18] == 0xFF) {
                parse_19byte_frame(g_rx_buf);
                memmove(g_rx_buf, g_rx_buf + 19, g_rx_len - 19);
                g_rx_len -= 19;
            } else {
                // Bad alignment. Drop one byte and search again.
                memmove(g_rx_buf, g_rx_buf + 1, g_rx_len - 1);
                g_rx_len -= 1;
            }
        }
    }
}

static bool ch340_rx_callback(const uint8_t *data, size_t data_len, void *arg)
{
    if (data == nullptr || data_len == 0) {
        return true;
    }

    feed_rx_bytes(data, data_len);
    return true;
}

static void ch340_event_callback(const cdc_acm_host_dev_event_data_t *event, void *user_ctx)
{
    if (event == nullptr) {
        return;
    }

    switch (event->type) {
    case CDC_ACM_HOST_DEVICE_DISCONNECTED:
        ESP_LOGW(TAG, "CH34x disconnected");
        break;
    case CDC_ACM_HOST_ERROR:
        ESP_LOGE(TAG, "CDC-ACM error: %d", event->data.error);
        break;
    case CDC_ACM_HOST_SERIAL_STATE:
        ESP_LOGI(TAG, "Serial state: 0x%04X", event->data.serial_state.val);
        break;
    case CDC_ACM_HOST_NETWORK_CONNECTION:
        ESP_LOGI(TAG, "Network connection event: %d", event->data.network_connected);
        break;
    default:
        break;
    }
}

static esp_err_t try_open_ch34x(uint16_t pid,
                                const cdc_acm_host_device_config_t *dev_config,
                                std::unique_ptr<esp_usb::CH34x> &dev)
{
    try {
        dev.reset(new esp_usb::CH34x(pid, dev_config, 0));
        return ESP_OK;
    } catch (esp_err_t err) {
        dev.reset();
        return err;
    } catch (...) {
        dev.reset();
        return ESP_FAIL;
    }
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 CH34x host + UDP start");

    wifi_init_sta();
    udp_init_sender();

    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&host_config));

    xTaskCreate(usb_lib_task, "usb_lib", 4096, NULL, 10, NULL);

    cdc_acm_host_driver_config_t cdc_driver_config = {};
    cdc_driver_config.driver_task_stack_size = 4096;
    cdc_driver_config.driver_task_priority = 10;
    cdc_driver_config.xCoreID = 0;
    cdc_driver_config.new_dev_cb = NULL;
    ESP_ERROR_CHECK(cdc_acm_host_install(&cdc_driver_config));

    cdc_acm_host_device_config_t dev_config = {};
    dev_config.connection_timeout_ms = 5000;
    dev_config.out_buffer_size = 256;
    dev_config.in_buffer_size = 512;
    dev_config.event_cb = ch340_event_callback;
    dev_config.data_cb = ch340_rx_callback;
    dev_config.user_arg = NULL;

    const uint16_t pid_list[] = {CH340_PID_1, CH340_PID, CH341_PID};

    ESP_LOGI(TAG, "Waiting for CH340/CH341 device...");

    while (true) {
        std::unique_ptr<esp_usb::CH34x> ch34x_dev;
        esp_err_t last_err = ESP_ERR_NOT_FOUND;

        for (uint16_t pid : pid_list) {
            last_err = try_open_ch34x(pid, &dev_config, ch34x_dev);
            if (last_err == ESP_OK) {
                ESP_LOGI(TAG, "CH34x connected, PID=0x%04X", pid);
                break;
            }
        }

        if (ch34x_dev) {
            cdc_acm_line_coding_t line_coding = {
                .dwDTERate = 115200,
                .bCharFormat = 0,
                .bParityType = 0,
                .bDataBits = 8,
            };

            ESP_ERROR_CHECK(ch34x_dev->line_coding_set(&line_coding));
            ESP_ERROR_CHECK(ch34x_dev->set_control_line_state(true, true));

            vTaskDelay(pdMS_TO_TICKS(300));

            ESP_LOGI(TAG, "Send start command");
            esp_err_t tx_err = ch34x_dev->tx_blocking(START_CMD, sizeof(START_CMD), 1000);
            if (tx_err == ESP_OK) {
                ESP_LOGI(TAG, "Start command sent");
            } else {
                ESP_LOGE(TAG, "Send failed: %s", esp_err_to_name(tx_err));
            }

            while (true) {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }

        ESP_LOGW(TAG, "CH340/CH341 not found: %s", esp_err_to_name(last_err));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
