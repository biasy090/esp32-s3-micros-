#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "imu_hal.h"

/**
 * 姿态估计层（本版需求：航向只用陀螺积分，不做复杂融合）
 *
 *  - 上电静止标定：采 N 帧角速度求平均作为零偏（支架装得有点歪，所以每次开机必须标）
 *  - yaw：只积分去偏后的 gz（dps × s = 度），逆时针为正，范围 [-180, 180]
 *  - roll / pitch：加速度计直接解算，仅打印观察，不参与控制
 *
 * 线程模型：imu_task(100Hz) 调 imu_attitude_update() 写；
 *          odom / 控制任务用 imu_attitude_get() 读快照，临界区保护。
 */
typedef struct {
    float gx_bias;   // dps
    float gy_bias;   // dps
    float gz_bias;   // dps
} imu_attitude_cfg_t;

typedef struct {
    float yaw_deg;     // 陀螺积分航向（度，相对清零时刻，逆时针为正）
    float gz_dps;      // 去偏后的 z 轴角速度 dps
    float roll_deg;
    float pitch_deg;
    bool  valid;       // 收到过至少一帧有效数据
} imu_att_state_t;

/** 上电静止标定：每 IMU_PERIOD_MS 采一帧，共 samples 帧取平均 → 输出零偏。需 imu_hal_init() 已成功。 */
esp_err_t imu_attitude_calibrate(int samples, imu_attitude_cfg_t *out_cfg);

/** 载入零偏、清状态（在启动 imu_task 前调用） */
void imu_attitude_init(const imu_attitude_cfg_t *cfg);

/** 航向清零（保留零偏）。上电自检转完轮子后调用一次，让 /odom 的 yaw 从 0 开始 */
void imu_attitude_zero_yaw(void);

/** 每收到一帧有效样本调用一次（imu_task 100Hz） */
void imu_attitude_update(const imu_sample_t *s);

/** 任意任务读快照；返回 true 表示数据有效 */
bool imu_attitude_get(imu_att_state_t *out);