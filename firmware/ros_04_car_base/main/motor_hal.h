#pragma once

#include <stdbool.h>
#include "esp_err.h"

// 占空比上限：25kHz / 10MHz 分辨率 → 满量程 400 计数，75% 安全限 → 300
#define MOTOR_DUTY_MAX  300

/**
 * @brief 初始化 4 路 MCPWM 电机驱动（只碰硬件，不含任何业务逻辑）
 */
void motor_hal_init(void);

/**
 * @brief 设置单路占空比
 * @param idx  车轮下标（WHEEL_FL/RL/FR/RR）
 * @param duty -MOTOR_DUTY_MAX ~ +MOTOR_DUTY_MAX，符号即 H 桥方向
 */
void motor_hal_set_duty(int idx, int duty);

/**
 * @brief 单路停止
 * @param brake true=刹车（下桥臂短接），false=滑行（悬浮）
 */
void motor_hal_stop(int idx, bool brake);

void motor_hal_stop_all(bool brake);

/**
 * @brief 读回最近一次写入的占空比，供遥测用
 */
int motor_hal_get_duty(int idx);
