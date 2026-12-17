#pragma once

#include <stdint.h>

/**
 * @brief 初始化 4 路 PCNT 正交解码（AB 相）
 */
void encoder_hal_init(void);

/**
 * @brief 读原始累计计数（未做任何方向修正）
 * 用于上电探针标定：正占空比下计数往哪个方向走
 */
int32_t encoder_hal_raw(int idx);

/**
 * @brief 读自上次调用以来的增量（原始计数，未做方向修正）
 * 由闭环层按每周期的节拍调用
 */
int32_t encoder_hal_delta_raw(int idx);

/**
 * @brief 清空增量基准（开始新一段测试前调用，避免把旧增量算进来）
 */
void encoder_hal_reset_delta(void);
