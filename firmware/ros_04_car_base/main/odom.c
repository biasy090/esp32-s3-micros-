#include "odom.h"
#include "kinematics.h"
#include "imu_attitude.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"

// 陀螺 yaw 与车体坐标（逆时针为正）的方向一致性：实测左转时 yaw 应增大；反了就改 -1
#define IMU_YAW_SIGN    (+1.0f)
#define DEG2RAD_F       0.0174532925f

// 双核同时访问保护：速度环任务(core1)写，micro-ROS 任务(core0)读
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static odom_state_t s_state;
static float s_prev_vx;
static float s_prev_vy;
static bool  s_has_prev;

static float wrap_pi(float a)
{
    while (a > (float)M_PI)  a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

void odom_reset(void)
{
    portENTER_CRITICAL(&s_lock);
    memset(&s_state, 0, sizeof(s_state));
    s_prev_vx = 0.0f;
    s_prev_vy = 0.0f;
    s_has_prev = false;
    portEXIT_CRITICAL(&s_lock);
}

void odom_update(const float wheel_mps[WHEEL_NUM], float dt_s)
{
    float vx, vy, wz;
    kinematics_forward(wheel_mps, &vx, &vy, &wz);

    // IMU 航向（陀螺积分 yaw，度 → 弧度）；无有效帧时回退到编码器积分
    imu_att_state_t imu;
    bool imu_ok = imu_attitude_get(&imu);

    if (!(dt_s > 0.0f) || dt_s > 0.1f) {
        // 首周期或异常 dt：只更新瞬时速度，不积分
        portENTER_CRITICAL(&s_lock);
        s_state.vx = vx;
        s_state.vy = vy;
        s_state.wz = wz;
        s_state.imu_ok = imu_ok;
        portEXIT_CRITICAL(&s_lock);
        return;
    }

    portENTER_CRITICAL(&s_lock);
    // 中点法：用本周期与上周期速度的平均，航向取半周期中点
    float pvx = s_has_prev ? s_prev_vx : vx;
    float pvy = s_has_prev ? s_prev_vy : vy;
    float mvx = 0.5f * (vx + pvx);
    float mvy = 0.5f * (vy + pvy);

    // yaw：优先用 IMU 陀螺积分（不依赖轮子是否打滑），否则退回编码器积分
    float yaw_enc_new = wrap_pi(s_state.yaw_enc + wz * dt_s);
    float yaw_new = imu_ok ? wrap_pi(IMU_YAW_SIGN * imu.yaw_deg * DEG2RAD_F) : yaw_enc_new;

    float yaw_prev = s_state.yaw;
    float yaw_mid  = yaw_prev + 0.5f * wrap_pi(yaw_new - yaw_prev);
    float c = cosf(yaw_mid);
    float s = sinf(yaw_mid);

    s_state.x += (mvx * c - mvy * s) * dt_s;
    s_state.y += (mvx * s + mvy * c) * dt_s;
    s_state.yaw = yaw_new;
    s_state.yaw_enc = yaw_enc_new;
    s_state.vx = vx;
    s_state.vy = vy;
    s_state.wz = wz;
    s_state.imu_ok = imu_ok;
    s_state.valid = true;

    s_prev_vx = vx;
    s_prev_vy = vy;
    s_has_prev = true;
    portEXIT_CRITICAL(&s_lock);
}

void odom_get(odom_state_t *out)
{
    if (out == NULL) return;
    portENTER_CRITICAL(&s_lock);
    *out = s_state;
    portEXIT_CRITICAL(&s_lock);
}