#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "car_config.h"

typedef struct {
    float target[WHEEL_NUM];     // 目标线速度 m/s（车轮前进为正）
    float measured[WHEEL_NUM];   // 实测线速度 m/s
    int   duty[WHEEL_NUM];       // 实际下发占空比
    bool  enabled;
    bool  fault;                 // 触发保护后置位并锁存
    char  fault_msg[48];
} speed_status_t;

/**
 * @brief 上电标定每轮“起步占空比”（机械死区）
 *
 * 必须在车轮悬空、可自由转动的状态下调用。做法是逐级加占空比，
 * 记录轮子刚开始转动的那一级，作为 PID 的固定前馈，使低速目标也推得动。
 *
 * @param out_dz 输出每轮起步占空比（正值，占空比计数）
 */
esp_err_t speed_loop_calibrate_deadzone(float out_dz[WHEEL_NUM]);

/**
 * @brief 初始化 4 路速度闭环
 * @param enc_sign 每路编码器方向系数（测量得到，使“车轮前进 → 速度为正”）
 */
esp_err_t speed_loop_init(const float enc_sign[WHEEL_NUM]);

/**
 * @brief 使能/停用速度环（四轮目标由 chassis_ctrl 外环每 10ms 给出）
 *
 * run=true 时若原来未使能，会清 ramp 状态并重置编码器增量；
 * 命令刷新不会清卡死/饱和计时器，避免“指令一密集保护就失效”。
 */
void speed_loop_set_running(bool run);

/**
 * @brief 停机：unlock 控制权并刹车/滑行
 */
void speed_loop_stop(bool brake);

void speed_loop_get(speed_status_t *st);

/**
 * @brief 人工清除保护锁存（teleop r 键 / ROS fault_clear）。
 *        只清标志不使能；障碍仍在的话会在下一个保护窗口重新锁存。
 */
void speed_loop_clear_fault(void);

/**
 * @brief 请求一次“原点重置”（线程安全，异步生效，10ms 内完成）：
 *        把当前车头朝向定为 IMU yaw = 0，里程计 x/y/yaw 清零，外环积分与航向基准对齐。
 *        上电自检 / 搬车都会改变朝向，所以在收到第一条运动指令时调用一次。
 */
void speed_loop_reset_origin(void);

/**
 * @brief 喂狗：每次收到 cmd_vel（任意值）时调用，记录指令到达时间戳。
 *
 * 安全看门狗本体在 speed_task（10ms 实时任务，core1）里：
 * 若使能状态下超过 CMD_WATCHDOG_MS 没喂狗 → 本地 speed_loop_stop(true) 刹车。
 * 它不依赖 micro-ROS 任务/WiFi/agent/Linux 网关是否存活，是最后一道安全兜底。
 */
void speed_loop_kick(void);
