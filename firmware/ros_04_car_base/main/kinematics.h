#pragma once

#include "car_config.h"

/**
 * @brief 麦轮全向逆运动学（REP-103：x 前、y 左、wz 逆时针为正）
 * @param vx 纵向 m/s，向车头为正
 * @param vy 横向 m/s，向车左为正
 * @param wz 角速度 rad/s，俯视逆时针为正
 * @param wheel 输出四轮线速度，下标 WHEEL_FL/RL/FR/RR，"车轮前进为正"
 *
 * 只做几何解算，不管电机极性（极性在执行层 MOTOR_SIGN）。
 * vy=0 时退化为差速形式，与 test_11 验收数据兼容。
 */
void kinematics_inverse(float vx, float vy, float wz, float wheel[WHEEL_NUM]);

/**
 * @brief 麦轮正运动学：四轮实测 → 车身 (vx, vy, wz)
 */
void kinematics_forward(const float wheel[WHEEL_NUM], float *vx, float *vy, float *wz);
