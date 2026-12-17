#include "kinematics.h"

/**
 * 麦轮全向解算（X 型辊子布局，REP-103 车体坐标：x 前、y 左、wz 逆时针正）
 * 2026-11-29：自转力臂按轮取值（装配左右不对称 3mm，宏在 car_config.h）。
 *
 * 逆解：FL = vx - vy - lever_FL*wz ；RL = vx + vy - lever_RL*wz
 *       FR = vx + vy + lever_FR*wz ；RR = vx - vy + lever_RR*wz
 * 正解：vx = 四轮和/4；vy = (-FL+RL+FR-RR)/4；wz = (-FL-RL+FR+RR)/lever_sum
 */
void kinematics_inverse(float vx, float vy, float wz, float wheel[WHEEL_NUM])
{
    wheel[WHEEL_FL] = vx - vy - wz * TURN_LEVER_FL;
    wheel[WHEEL_RL] = vx + vy - wz * TURN_LEVER_RL;
    wheel[WHEEL_FR] = vx + vy + wz * TURN_LEVER_FR;
    wheel[WHEEL_RR] = vx - vy + wz * TURN_LEVER_RR;
}

void kinematics_forward(const float wheel[WHEEL_NUM], float *vx, float *vy, float *wz)
{
    float fl = wheel[WHEEL_FL], rl = wheel[WHEEL_RL];
    float fr = wheel[WHEEL_FR], rr = wheel[WHEEL_RR];

    *vx = (fl + rl + fr + rr) * 0.25f;
    *vy = (-fl + rl + fr - rr) * 0.25f;
    *wz = (-fl - rl + fr + rr) / TURN_LEVER_SUM;
}
