#include <string.h>
#include <stdio.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_wifi.h"

#include <uros_network_interfaces.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/bool.h>

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <rmw_microros/rmw_microros.h>
#endif

#define LED_GPIO          GPIO_NUM_45
#define LED_ACTIVE_LEVEL  1

/* 与 agent 侧保持一致的 ROS domain，默认 0 */
#ifndef ROS_DOMAIN_ID
#define ROS_DOMAIN_ID     0
#endif

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed at line %d: %d\n",__LINE__,(int)temp_rc);vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Soft fail at line %d: %d\n",__LINE__,(int)temp_rc);}}

static bool led_state = false;

/* 关联失败时把扫到的同名 AP 明细打印出来：BSSID/信道/RSSI/认证方式，
   用来判断板子到底在跟哪台 AP 握手、AP 广播的是什么加密。
   authmode: 0=OPEN 1=WEP 2=WPA 3=WPA2 4=WPA/WPA2 5=WPA2-ENT 6=WPA3 7=WPA2/WPA3 */
static void dump_ap_scan(void)
{
    wifi_scan_config_t sc = {0};
    sc.ssid = (uint8_t *)CONFIG_ESP_WIFI_SSID;
    sc.show_hidden = true;

    esp_err_t err = esp_wifi_scan_start(&sc, true);
    if (err != ESP_OK) {
        ESP_LOGE("SCAN", "scan_start failed: %s", esp_err_to_name(err));
        return;
    }

    uint16_t num = 16;
    wifi_ap_record_t recs[16];
    esp_wifi_scan_get_ap_records(&num, recs);
    ESP_LOGW("SCAN", "matched %u AP(s) for SSID %s", num, CONFIG_ESP_WIFI_SSID);
    for (uint16_t i = 0; i < num; i++) {
        ESP_LOGW("SCAN", "AP%u bssid=%02x:%02x:%02x:%02x:%02x:%02x ch=%d rssi=%d authmode=%d ssid=%s",
                 i,
                 recs[i].bssid[0], recs[i].bssid[1], recs[i].bssid[2],
                 recs[i].bssid[3], recs[i].bssid[4], recs[i].bssid[5],
                 recs[i].primary, recs[i].rssi, (int)recs[i].authmode, recs[i].ssid);
    }

    uint8_t primary = 0, second = 0;
    wifi_second_chan_t sc2 = WIFI_SECOND_CHAN_NONE;
    wifi_ap_record_t cur;
    if (esp_wifi_sta_get_ap_info(&cur) == ESP_OK) {
        ESP_LOGW("SCAN", "STA is associated: ch=%d rssi=%d authmode=%d",
                 cur.primary, cur.rssi, (int)cur.authmode);
    } else {
        ESP_LOGW("SCAN", "STA not associated");
    }
    (void)primary; (void)second; (void)sc2;
}

static void led_init(void)
{
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << LED_GPIO);
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);
    gpio_set_level(LED_GPIO, !LED_ACTIVE_LEVEL);
}

static void led_write(bool on)
{
    led_state = on;
    gpio_set_level(LED_GPIO, on ? LED_ACTIVE_LEVEL : !LED_ACTIVE_LEVEL);
    printf("[LED] %s\n", on ? "ON" : "OFF");
}

static void led_cmd_callback(const void * msgin)
{
    const std_msgs__msg__Bool * msg = (const std_msgs__msg__Bool *)msgin;
    printf("[ROS] recv /led_cmd data=%d\n", msg->data);
    led_write(msg->data);
}

void micro_ros_task(void * arg)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();

    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
    rmw_init_options_t * rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP,
                                             CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));
#endif

    /* 反复尝试建立与 agent 的连接，避免 agent 没起来时节点直接退出 */
    while (true) {
        rcl_ret_t rc = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
        if (rc == RCL_RET_OK) {
            printf("[ROS] connected to agent %s:%s\n",
                   CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
            break;
        }
        printf("[ROS] agent not ready (rc=%d), retry in 3s\n", (int)rc);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "esp32_led_node", "", &support));

    /* 订阅开关灯指令 */
    rcl_subscription_t led_sub;
    std_msgs__msg__Bool led_msg;
    RCCHECK(rclc_subscription_init_default(
        &led_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "led_cmd"));

    /* 发布当前灯状态，方便在 ROS 侧确认双向链路 */
    rcl_publisher_t state_pub;
    std_msgs__msg__Bool state_msg;
    RCCHECK(rclc_publisher_init_default(
        &state_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "led_state"));
    state_msg.data = false;

    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    RCCHECK(rclc_executor_add_subscription(&executor, &led_sub, &led_msg,
                                           &led_cmd_callback, ON_NEW_DATA));

    printf("[ROS] node esp32_led_node up, waiting on /led_cmd\n");

    while (true) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        state_msg.data = led_state;
        RCSOFTCHECK(rcl_publish(&state_pub, &state_msg, NULL));
        usleep(100000);
    }

    RCCHECK(rcl_subscription_fini(&led_sub, &node));
    RCCHECK(rcl_publisher_fini(&state_pub, &node));
    RCCHECK(rcl_node_fini(&node));
    vTaskDelete(NULL);
}

void app_main(void)
{
#if defined(CONFIG_MICRO_ROS_ESP_NETIF_WLAN) || defined(CONFIG_MICRO_ROS_ESP_NETIF_ENET)
    ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif

    led_init();
    printf("LED on GPIO45 ready, starting micro-ROS task\n");

    dump_ap_scan();

    xTaskCreate(micro_ros_task,
                "uros_task",
                24 * 1024,
                NULL,
                5,
                NULL);
}
