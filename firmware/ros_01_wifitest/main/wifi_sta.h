#ifndef WIFI_STA_H
#define WIFI_STA_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/**
 * @brief 初始化 WiFi STA 并开始连接（阻塞很短，连接在后台事件里完成）
 *
 * SSID 与密码来自 Kconfig：idf.py menuconfig → Example Configuration
 */
esp_err_t wifi_sta_init(void);

/**
 * @brief 等待连接成功或失败
 * @param timeout_ms 最长等待时间
 * @return true = 已连上并拿到 IP
 */
bool wifi_sta_wait_connected(uint32_t timeout_ms);

/**
 * @brief 当前是否已连接（以持有 IP 为准）
 */
bool wifi_sta_is_connected(void);

/**
 * @brief 取当前 IP 字符串，未连接返回 "0.0.0.0"
 */
void wifi_sta_get_ip(char *buf, int len);

/**
 * @brief 当前 AP 的 RSSI（dBm），未连接返回 0
 */
int8_t wifi_sta_rssi(void);

/**
 * @brief 主动触发一次重连（用于上层看门狗）
 */
esp_err_t wifi_sta_reconnect(void);

/**
 * @brief 打印本机 STA 的 MAC（路由器白名单要用）
 */
void wifi_sta_print_mac(void);

#endif
