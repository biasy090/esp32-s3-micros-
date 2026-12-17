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
 * @brief 下发四轮目标速度（m/s），内部换算成每周期脉冲数
 */
void speed_loop_set_target(const float wheel_target[WHEEL_NUM]);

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
