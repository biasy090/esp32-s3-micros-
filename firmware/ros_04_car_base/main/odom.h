#pragma once

#include <stdbool.h>
#include "car_config.h"

/**
 * 里程计（odometry）模块
 *
 * 放在 10ms 速度环任务里每周期调用一次（而不是原先 10Hz 的 ROS 定时器里
 * 每 100ms 才积一次），用实际时间戳 dt 做中点法积分：
 *   - 输入：四轮实测线速度（m/s，车轮前进为正）
 *   - 车体系速度：kinematics_forward → vx / vy / wz
 *   - 世界系位姿：x / y / yaw（rad，逆时针为正，范围 [-pi, pi]）
 *
 * 线程模型：odom_update 只在速度环任务上下文调用；odom_get / odom_reset
 * 可被 ROS 任务调用，内部用临界区保护，拷贝一份快照出去。
 */
typedef struct {
    float x;       // m
    float y;       // m
    float yaw;     // rad，逆时针为正 —— IMU 有效时用陀螺积分 yaw（融合后对外输出）
    float yaw_enc; // rad —— 纯编码器积分 yaw（对照用，也是 IMU 失效时的回退）
    float vx;      // 车体系，m/s
    float vy;      // 车体系，m/s
    float wz;      // rad/s
    bool  valid;   // 至少完成过一次有效积分
    bool  imu_ok;  // 本周期 yaw 是否来自 IMU
} odom_state_t;

void odom_reset(void);

/** 每控制周期调用一次。dt_s <= 0 或太大（>100ms，视为丢帧）时只更新瞬时速度不积分。 */
void odom_update(const float wheel_mps[WHEEL_NUM], float dt_s);

void odom_get(odom_state_t *out);