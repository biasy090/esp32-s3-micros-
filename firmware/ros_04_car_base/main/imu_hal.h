#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/**
 * IMU 在车体上的安装朝向：芯片坐标系相对车体坐标系，绕 Z 轴逆时针（俯视）转过的角度
 *   0   ：芯片 x 朝车头、y 朝车身左侧（标准装法，车体系即芯片系）
 *   90  ：实测当前装法（芯片 +Y 朝车尾、+X 朝车左）
 *   其余：0/90/180/270 有效，改这里一处即可，HAL 出口统一输出车体系
 */
#define IMU_MOUNT_ROT_Z_DEG 90

/**
 * 一帧 IMU 采样数据（已完成单位换算 + 安装朝向修正）
 * 坐标系统一为车体系：x 前 / y 左 / z 上
 * 加速度单位 g，角速度单位 dps，时间戳单位微秒（读取完成时刻）
 */
typedef struct {
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    int64_t ts_us;
} imu_sample_t;

esp_err_t imu_hal_init(void);
esp_err_t imu_hal_read(imu_sample_t *out);
uint32_t imu_hal_error_count(void);
