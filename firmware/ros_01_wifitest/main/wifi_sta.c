#include "wifi_sta.h"

#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_check.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#define TAG "WIFI_STA"

//==================== 参数 ====================
#define WIFI_CONNECTED_BIT   BIT0
#define WIFI_FAIL_BIT        BIT1
#define WIFI_MAX_RETRY       CONFIG_WIFI_MAXIMUM_RETRY

static EventGroupHandle_t s_events = NULL;
static volatile bool s_connected = false;
static volatile int  s_retry = 0;
static char s_ip[20] = "0.0.0.0";

static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();

    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_connected = false;
        if (s_retry < WIFI_MAX_RETRY) {
            s_retry++;
            ESP_LOGW(TAG, "断开，重连 %d/%d", s_retry, WIFI_MAX_RETRY);
            esp_wifi_connect();
        } else {
            ESP_LOGE(TAG, "连续 %d 次连不上，标记失败", WIFI_MAX_RETRY);
            xEventGroupSetBits(s_events, WIFI_FAIL_BIT);
        }

    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *evt = (ip_event_got_ip_t *)data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&evt->ip_info.ip));
        s_retry = 0;
        s_connected = true;
        ESP_LOGI(TAG, "连上了，IP = %s", s_ip);
        xEventGroupSetBits(s_events, WIFI_CONNECTED_BIT);
    }
}

static esp_err_t nvs_init_once(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS 需要重新格式化");
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "NVS 擦除失败");
        ret = nvs_flash_init();
    }
    return ret;
}

esp_err_t wifi_sta_init(void)
{
    ESP_RETURN_ON_ERROR(nvs_init_once(), TAG, "NVS 初始化失败");

    s_events = xEventGroupCreate();
    if (s_events == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif 初始化失败");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "事件循环创建失败");
    if (esp_netif_create_default_wifi_sta() == NULL) {
        return ESP_FAIL;
    }

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init_cfg), TAG, "wifi init 失败");

    esp_event_handler_instance_t inst_any, inst_ip;
    ESP_RETURN_ON_ERROR(
        esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                            &event_handler, NULL, &inst_any),
        TAG, "注册 WIFI_EVENT 失败");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                            &event_handler, NULL, &inst_ip),
        TAG, "注册 IP_EVENT 失败");

    wifi_config_t wc;
    memset(&wc, 0, sizeof(wc));
    strncpy((char *)wc.sta.ssid, CONFIG_WIFI_SSID, sizeof(wc.sta.ssid) - 1);
    strncpy((char *)wc.sta.password, CONFIG_WIFI_PASSWORD, sizeof(wc.sta.password) - 1);
    // 空密码 = 开放网络，否则按 WPA2 起步（WPA3 由 threshold 自动放宽）
    wc.sta.threshold.authmode = (strlen(CONFIG_WIFI_PASSWORD) == 0)
                                ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "设置 STA 模式失败");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wc), TAG, "写入 SSID/密码失败");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "wifi start 失败");

    // micro-ROS 对延迟敏感，关掉省电（默认 PS 会让响应抖动到几十毫秒）
    esp_wifi_set_ps(WIFI_PS_NONE);

    ESP_LOGI(TAG, "STA 启动，目标 SSID=\"%s\"", CONFIG_WIFI_SSID);
    return ESP_OK;
}

bool wifi_sta_wait_connected(uint32_t timeout_ms)
{
    if (s_events == NULL) return false;

    EventBits_t bits = xEventGroupWaitBits(s_events,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE,
                                           pdMS_TO_TICKS(timeout_ms));
    return (bits & WIFI_CONNECTED_BIT) != 0;
}

bool wifi_sta_is_connected(void)
{
    return s_connected;
}

void wifi_sta_get_ip(char *buf, int len)
{
    if (buf == NULL || len <= 0) return;
    snprintf(buf, len, "%s", s_ip);
}

int8_t wifi_sta_rssi(void)
{
    if (!s_connected) return 0;
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return 0;
    return ap.rssi;
}

esp_err_t wifi_sta_reconnect(void)
{
    if (s_connected) return ESP_OK;
    s_retry = 0;
    xEventGroupClearBits(s_events, WIFI_FAIL_BIT);
    return esp_wifi_connect();
}

void wifi_sta_print_mac(void)
{
    uint8_t mac[6] = {0};
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) != ESP_OK) {
        ESP_LOGW(TAG, "读取 MAC 失败");
        return;
    }
    ESP_LOGI(TAG, "STA MAC = %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}
