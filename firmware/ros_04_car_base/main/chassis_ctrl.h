#pragma once

#include <stdbool.h>
#include "car_config.h"

/**
 * chassis_ctrl —— 车体级外环控制（10ms，在 speed_loop 的 speed_task 内调用）
 *
 * 职责：
 *   1) 航向保持：|wz 指令| < WZ_CMD_EPS 时，用里程计 yaw 把车头锁在进入直行那一刻的角度；
 *      主动转向（wz != 0）时基准跟随当前航向，不干预转向。
 *   2) 车体速度修正：对 vx / vy / wz 做 PI 修正，再 kinematics_inverse 得到四轮目标，
 *      交给 speed_loop 的单轮内环（速度环）去执行。
 *
 * 层次：
 *   ROS cmd_vel → chassis_ctrl_set_cmd(vx, vy, wz)
 *   speed_task(10ms): odom_update → chassis_ctrl_step → 四轮目标 → 单轮 PID → 电机
 *
 * 线程约定：
 *   - chassis_ctrl_set_cmd() 在 micro-ROS 任务里调用；
 *   - chassis_ctrl_step() / chassis_ctrl_reset() 只在 speed_task 上下文调用。
 *   两边共享的只有三个 float 指令量（单写单读，32 位对齐，无需锁）。
 */
void chassis_ctrl_reset(void);          // 清积分、航向基准对齐当前车头（停机时每周期调）
void chassis_ctrl_set_cmd(float vx, float vy, float wz);   // m/s, m/s, rad/s
void chassis_ctrl_step(float dt_s, float wheel_target[WHEEL_NUM]);