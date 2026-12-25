// ros_04_car_base：test_11 底盘四层 + micro-ROS 接口层
//
// 分层不变量（沿用 test_11）：
//   motor_hal / encoder_hal / battery_mon  硬件管家
//   speed_loop                             唯一写占空比的控制层（10ms 任务）
//   kinematics                             纯几何（本版含 vy 全向）
//   本文件                                 装配 + ROS 接口（cmd_vel 订阅 / odom 发布）
//
// 状态归属：s_cmd / s_odom 只被 micro_ros_task 内的两个回调读写
//（subscription_callback 与 timer_callback 都在同一 executor 里顺序执行，无跨任务竞争）。

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"

#include <uros_network_interfaces.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/int32.h>

#include "car_config.h"
#include "motor_hal.h"
#include "encoder_hal.h"
#include "speed_loop.h"
#include "kinematics.h"
#include "chassis_ctrl.h"
#include "odom.h"
#include "battery_mon.h"
#include "battery_guard.h"
#include "imu_hal.h"
#include "imu_attitude.h"

#define TAG "CAR_ROS"

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)temp_rc);vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Continuing.\n",__LINE__,(int)temp_rc);}}

//==================== 接口参数 ====================
#define ROS_DOMAIN_ID        0
#define CMD_VEL_TIMEOUT_MS   300     // 超过此时长没收到 cmd_vel → 刹车（与 speed_task 本地看门狗阈值一致）
                                     // 注意：本回调跑在 micro-ROS 任务里；真正独立兜底在 speed_task 的 300ms 看门狗
#define ODOM_PERIOD_MS       100     // 里程计发布 10Hz
#define VXY_LIMIT_MPS        0.60f   // 指令限幅（2026-11-29 用户三档 0.2/0.4/0.6）
#define WZ_LIMIT_RPS         2.00f

//==================== 上电探针（与 test_11 相同）====================
// 探针占空比递进：旧版最高只到 240(60%)，电池偏低/静摩擦大时 240 可能刚好点不着，
// 导致 FL 一类“临界轮”被误判为没转起来。扩到上限 300(75%) 并逐级打印计数，方便定位。
static const int k_probe_duty[] = {160, 200, 240, 260, 280, 300};
#define PROBE_LEVELS     (sizeof(k_probe_duty)/sizeof(k_probe_duty[0]))
#define PROBE_MS         300
#define PROBE_COAST_MS   120
#define PROBE_SETTLE_MS  300
#define PROBE_MIN_COUNTS 30

static const char *k_name[WHEEL_NUM] = {"FL", "RL", "FR", "RR"};

static int32_t probe_wheel(int idx)
{
    int32_t best = 0;
    for (size_t lv = 0; lv < PROBE_LEVELS; lv++) {
        motor_hal_stop_all(true);
        vTaskDelay(pdMS_TO_TICKS(PROBE_SETTLE_MS));
        int32_t c0 = encoder_hal_raw(idx);
        motor_hal_set_duty(idx, k_probe_duty[lv]);
        vTaskDelay(pdMS_TO_TICKS(PROBE_MS));
        motor_hal_stop(idx, true);
        vTaskDelay(pdMS_TO_TICKS(PROBE_COAST_MS));
        int32_t d = encoder_hal_raw(idx) - c0;
        ESP_LOGI(TAG, "  探针 %s duty=%d (%2.0f%%) 计数 %+ld",
                 k_name[idx], k_probe_duty[lv], 100.0f * k_probe_duty[lv] / 400.0f, (long)d);
        if (labs((long)d) > labs((long)best)) best = d;
    }
    return best;
}

// 底盘上电自检：探针定编码器符号 → 死区标定 → 起闭环。失败返回 false。
static bool chassis_bringup(void)
{
    motor_hal_init();
    encoder_hal_init();
    motor_hal_stop_all(true);

    if (battery_mon_init()) {
        ESP_LOGI(TAG, "电池 %.2f V", battery_mon_read());
    }

    int32_t delta[WHEEL_NUM];
    for (int i = 0; i < WHEEL_NUM; i++) {
        delta[i] = probe_wheel(i);
        ESP_LOGI(TAG, "探针 %s 计数 %+ld", k_name[i], (long)delta[i]);
        if (labs((long)delta[i]) < PROBE_MIN_COUNTS) {
            ESP_LOGE(TAG, "%s 未转起来，底盘自检失败", k_name[i]);
            motor_hal_stop_all(true);
            return false;
        }
    }

    float dz[WHEEL_NUM];
    speed_loop_calibrate_deadzone(dz);

    const float sign_mot[WHEEL_NUM] = MOTOR_SIGN;
    float enc_sign[WHEEL_NUM];
    for (int i = 0; i < WHEEL_NUM; i++) {
        enc_sign[i] = ((delta[i] > 0) ? 1.0f : -1.0f) * sign_mot[i];
    }
    if (speed_loop_init(enc_sign) != ESP_OK) return false;

    ESP_LOGI(TAG, "底盘就绪：闭环 10ms，死区 %.0f/%.0f/%.0f/%.0f", dz[0], dz[1], dz[2], dz[3]);
    return true;
}

//==================== ROS 接口层状态（仅 micro_ros_task 上下文读写）====================
static struct {
    float vx, vy, wz;
    int64_t last_us;
    bool active;
} s_cmd;

// 滑行/刹车模式（teleop j 键切换）：true=零速时滑行(coast)，false=零速时刹车(brake)
static bool s_coast = false;

// 里程计本体在 odom.c，由 10ms 速度环任务每周期积分；ROS 定时器只做 10Hz 发布
static rcl_publisher_t s_odom_pub;
static nav_msgs__msg__Odometry s_odom_msg;
static char s_frame_odom[] = "odom";
static char s_frame_base[] = "base_link";

// 电池遥测（1Hz，odom timer 分频）：只读 guard 快照，报警本体在 guard 任务内不依赖 ROS
static rcl_publisher_t s_volt_pub;
static rcl_publisher_t s_low_pub;
static std_msgs__msg__Float32 s_volt_msg;
// 预编译 libmicroros 静态上限 MAX_PUBLISHERS=3：odom/volt/status 正好 3。
// /status 位掩码：bit0=低压 WARN，bit1=保护锁存 fault（合并原 battery_low 与 fault）
static rcl_publisher_t s_status_pub;
static std_msgs__msg__Int32 s_status_msg;
#define BATT_PUB_DIVIDER  (1000 / ODOM_PERIOD_MS)

static float clampf(float v, float lim)
{
    if (v > lim) return lim;
    if (v < -lim) return -lim;
    return v;
}

static void cmd_vel_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *t = (const geometry_msgs__msg__Twist *)msgin;

    // 喂狗（L0）：记录指令到达时间戳；10ms 实时任务发现超时就本地刹车，
    // 即使本任务/通信栈后面卡死也不影响安全兜底。
    speed_loop_kick();

    s_cmd.vx = clampf((float)t->linear.x,  VXY_LIMIT_MPS);
    s_cmd.vy = clampf((float)t->linear.y,  VXY_LIMIT_MPS);
    s_cmd.wz = clampf((float)t->angular.z, WZ_LIMIT_RPS);
    s_cmd.last_us = esp_timer_get_time();
    s_cmd.active = true;

    // 首次收到非零运动指令：把此刻车头朝向定为 0°
    // （上电自检把车轮架空转、之后再把车放下来，车头朝向必然变过，误差在这里一次性消掉）
    static bool s_origin_done = false;
    bool nonzero = (s_cmd.vx != 0.0f || s_cmd.vy != 0.0f || s_cmd.wz != 0.0f);
    if (!s_origin_done && nonzero) {
        s_origin_done = true;
        speed_loop_reset_origin();   // 下一个 10ms 周期里清 IMU yaw、odom、外环基准
        ESP_LOGI(TAG, "首条运动指令：以当前车头为 0° 重置航向/里程计原点");
    }

    // 只把车体系指令交给外环（chassis_ctrl）：航向保持 + 速度 PI 修正 + 全向逆解都在 10ms 任务里做
    chassis_ctrl_set_cmd(s_cmd.vx, s_cmd.vy, s_cmd.wz);
    if (s_cmd.vx == 0.0f && s_cmd.vy == 0.0f && s_cmd.wz == 0.0f) {
        speed_loop_stop(!s_coast);   // 零速指令：按模式刹车或滑行
    } else {
        speed_loop_set_running(true);
    }
}

static void coast_callback(const void *msgin)
{
    const std_msgs__msg__Bool *b = (const std_msgs__msg__Bool *)msgin;
    s_coast = b->data;
    ESP_LOGI(TAG, "停止模式切换：%s", s_coast ? "滑行 coast" : "刹车 brake");
    if (s_coast) {
        speed_loop_stop(false);
    } else if (s_cmd.active && (s_cmd.vx != 0.0f || s_cmd.vy != 0.0f || s_cmd.wz != 0.0f)) {
        chassis_ctrl_set_cmd(s_cmd.vx, s_cmd.vy, s_cmd.wz);
        speed_loop_set_running(true);
    } else {
        speed_loop_stop(true);
    }
}

static void fault_clear_callback(const void *msgin)
{
    const std_msgs__msg__Bool *b = (const std_msgs__msg__Bool *)msgin;
    if (b->data) {
        speed_loop_clear_fault();
    }
}

static void odom_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    if (timer == NULL) return;

    int64_t now = esp_timer_get_time();

    // ---- 指令超时保护 ----
    if (s_cmd.active && (now - s_cmd.last_us) > (int64_t)CMD_VEL_TIMEOUT_MS * 1000) {
        s_cmd.active = false;
        speed_loop_stop(!s_coast);
        ESP_LOGW(TAG, "cmd_vel 超时 %dms，%s", CMD_VEL_TIMEOUT_MS, s_coast ? "滑行" : "刹车");
    }

    // ---- 里程计：轮速正解 → 车体系积分到世界系 ----
    speed_status_t st;
    speed_loop_get(&st);

    // 运动期间 10Hz 逐轮遥测（target/measured/duty），落地排障用；静止不打
    if (st.target[0] != 0 || st.target[1] != 0 || st.target[2] != 0 || st.target[3] != 0) {
        ESP_LOGI(TAG, "t=%+.2f,%+.2f,%+.2f,%+.2f m=%+.2f,%+.2f,%+.2f,%+.2f d=%d,%d,%d,%d%s",
                 st.target[0], st.target[1], st.target[2], st.target[3],
                 st.measured[0], st.measured[1], st.measured[2], st.measured[3],
                 st.duty[0], st.duty[1], st.duty[2], st.duty[3],
                 st.fault ? " FAULT" : "");
    }

    // ---- 里程计快照（10ms 速度环已每周期积分，这里只取快照发布 10Hz）----
    odom_state_t od;
    odom_get(&od);

    // ---- 填消息 ----
    s_odom_msg.header.stamp.sec     = (int32_t)(now / 1000000);
    s_odom_msg.header.stamp.nanosec = (uint32_t)((now % 1000000) * 1000);
    s_odom_msg.pose.pose.position.x = od.x;
    s_odom_msg.pose.pose.position.y = od.y;
    s_odom_msg.pose.pose.orientation.z = sin((double)od.yaw * 0.5);
    s_odom_msg.pose.pose.orientation.w = cos((double)od.yaw * 0.5);
    s_odom_msg.twist.twist.linear.x  = od.vx;
    s_odom_msg.twist.twist.linear.y  = od.vy;
    s_odom_msg.twist.twist.angular.z = od.wz;

    RCSOFTCHECK(rcl_publish(&s_odom_pub, &s_odom_msg, NULL));

    // ---- 电池遥测 1Hz ----
    static int pub_div = 0;
    if (++pub_div >= BATT_PUB_DIVIDER) {
        pub_div = 0;
        battery_guard_snap_t g;
        battery_guard_get(&g);
        s_volt_msg.data = g.volt;
        s_status_msg.data = (g.low ? 1 : 0) | (st.fault ? 2 : 0);
        RCSOFTCHECK(rcl_publish(&s_volt_pub, &s_volt_msg, NULL));
        RCSOFTCHECK(rcl_publish(&s_status_pub, &s_status_msg, NULL));

        // IMU 对照日志 1Hz：陀螺 yaw / 编码器 yaw / 瞬时角速度
        imu_att_state_t is;
        if (imu_attitude_get(&is)) {
            ESP_LOGI(TAG, "IMU yaw=%+.1f enc=%+.1f gz=%+.2f tilt=%.1f/%.1f",
                     is.yaw_deg, od.yaw_enc * 57.29578f, is.gz_dps,
                     is.roll_deg, is.pitch_deg);
        }
    }
}

//==================== micro-ROS 任务 ====================
static void micro_ros_task(void *arg)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;

    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP,
                                             CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));

    while (1) {
        ESP_LOGI(TAG, "Connecting agent %s:%s", CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
        if (rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator) == RCL_RET_OK) {
            ESP_LOGI(TAG, "Connected agent");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "esp32_car", "", &support));

    // 订阅 /cmd_vel
    rcl_subscription_t cmd_sub;
    geometry_msgs__msg__Twist cmd_msg;
    RCCHECK(rclc_subscription_init_default(
        &cmd_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel"));

    // 订阅 /coast（Bool）：teleop j 键切换滑行/刹车模式
    rcl_subscription_t coast_sub;
    std_msgs__msg__Bool coast_msg;
    RCCHECK(rclc_subscription_init_default(
        &coast_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "coast"));

    // 订阅 /fault_clear（Bool）：teleop r 键人工清保护锁存（订阅数上限 3，正好用完）
    rcl_subscription_t clear_sub;
    std_msgs__msg__Bool clear_msg;
    RCCHECK(rclc_subscription_init_default(
        &clear_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "fault_clear"));

    // 发布 /odom
    memset(&s_odom_msg, 0, sizeof(s_odom_msg));
    s_odom_msg.header.frame_id.data = s_frame_odom;
    s_odom_msg.header.frame_id.size = strlen(s_frame_odom);
    s_odom_msg.header.frame_id.capacity = sizeof(s_frame_odom);
    s_odom_msg.child_frame_id.data = s_frame_base;
    s_odom_msg.child_frame_id.size = strlen(s_frame_base);
    s_odom_msg.child_frame_id.capacity = sizeof(s_frame_base);
    s_odom_msg.pose.pose.orientation.w = 1.0;

    RCCHECK(rclc_publisher_init_default(
        &s_odom_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        "odom"));

    RCCHECK(rclc_publisher_init_default(
        &s_volt_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "battery_voltage"));
    RCCHECK(rclc_publisher_init_default(
        &s_status_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "status"));

    rcl_timer_t odom_timer;
    RCCHECK(rclc_timer_init_default(&odom_timer, &support,
                                    RCL_MS_TO_NS(ODOM_PERIOD_MS), odom_timer_callback));

    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 4, &allocator));
    RCCHECK(rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg,
                                           &cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &coast_sub, &coast_msg,
                                           &coast_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &clear_sub, &clear_msg,
                                           &fault_clear_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &odom_timer));

    ESP_LOGI(TAG, "ROS 接口就绪：/cmd_vel /coast /fault_clear 订阅，/odom /battery_voltage /status 发布");

    while (1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(10000);
    }
    vTaskDelete(NULL);
}

//==================== IMU 采集任务（100Hz，只做陀螺积分航向）====================
static void imu_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t err_log_div = 0;
    while (1) {
        imu_sample_t s;
        if (imu_hal_read(&s) == ESP_OK) {
            imu_attitude_update(&s);
        } else if ((++err_log_div % 100) == 0) {
            ESP_LOGW(TAG, "IMU 读失败（累计 %lu 次）", (unsigned long)imu_hal_error_count());
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }
}

void app_main(void)
{
    printf("hello yahboom\n");

    // 上电第一件事：车体静止 → 标 IMU 陀螺零偏（支架略歪，每次开机都必须重标）
    imu_attitude_cfg_t imu_cfg;
    bool imu_ok = false;
    if (imu_hal_init() == ESP_OK && imu_attitude_calibrate(200, &imu_cfg) == ESP_OK) {
        imu_attitude_init(&imu_cfg);
        imu_ok = true;
    } else {
        ESP_LOGW(TAG, "IMU 不可用/标定失败，航向退回编码器积分");
    }

    if (!chassis_bringup()) {
        ESP_LOGE(TAG, "底盘自检失败，停机（检查电池/排线/悬空状态）");
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    battery_guard_start();   // 自检通过=电池真接通，才武装低压报警

    if (imu_ok) {
        // 自检期间轮子空转过，陀螺积分里已有残余角度：从 0 起算，再起 100Hz 采集任务
        imu_attitude_zero_yaw();
        xTaskCreatePinnedToCore(imu_task, "imu_task", 4096, NULL, 7, NULL, 0);
        ESP_LOGI(TAG, "IMU 任务启动：100Hz 陀螺积分航向（已清零，融入 /odom）");
    }

    ESP_ERROR_CHECK(uros_network_interface_initialize());
    esp_wifi_set_ps(WIFI_PS_NONE);   // micro-ROS 对延迟敏感，关省电

    xTaskCreate(micro_ros_task, "uros_task",
                CONFIG_MICRO_ROS_APP_STACK, NULL,
                CONFIG_MICRO_ROS_APP_TASK_PRIO, NULL);
}
