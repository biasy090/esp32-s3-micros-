#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "wifi_sta.h"

#define TAG "WIFI_TEST"

//==================== 测试参数 ====================
#define CONNECT_TIMEOUT_MS   20000     // 首次连接等待上限
#define REPORT_PERIOD_MS     2000      // 状态打印周期
#define RECONNECT_GAP_MS     30000     // 掉线后上层看门狗的重连间隔

void app_main(void)
{
    printf("hello yahboom\n");
    ESP_LOGI(TAG, "WiFi 组件测试启动");

    if (wifi_sta_init() != ESP_OK) {
        ESP_LOGE(TAG, "WiFi 初始化失败，测试中止");
        return;
    }
    wifi_sta_print_mac();

    bool ok = wifi_sta_wait_connected(CONNECT_TIMEOUT_MS);
    if (ok) {
        char ip[20];
        wifi_sta_get_ip(ip, sizeof(ip));
        ESP_LOGI(TAG, "========== 联网成功：IP = %s  RSSI = %d dBm ==========",
                 ip, wifi_sta_rssi());
    } else {
        ESP_LOGE(TAG, "========== 联网失败：%d 秒内未拿到 IP（见上方重试日志）==========",
                 CONNECT_TIMEOUT_MS / 1000);
    }

    // ---- 常驻监控：IP/RSSI 周期打印，掉线由上层看门狗兜底重连 ----
    char ip[20] = "0.0.0.0";
    int since_disconnect_ms = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(REPORT_PERIOD_MS));

        if (wifi_sta_is_connected()) {
            since_disconnect_ms = 0;
            wifi_sta_get_ip(ip, sizeof(ip));
            ESP_LOGI(TAG, "在线 IP=%s RSSI=%d dBm", ip, wifi_sta_rssi());
        } else {
            since_disconnect_ms += REPORT_PERIOD_MS;
            ESP_LOGW(TAG, "离线，已断 %d 秒", since_disconnect_ms / 1000);
            if (since_disconnect_ms >= RECONNECT_GAP_MS) {
                since_disconnect_ms = 0;
                ESP_LOGW(TAG, "上层看门狗：重新触发连接");
                wifi_sta_reconnect();
            }
        }
    }
}
