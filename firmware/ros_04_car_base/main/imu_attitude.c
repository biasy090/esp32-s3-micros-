#include "imu_attitude.h"
#include "car_config.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#define TAG "IMU_ATT"

#define RAD2DEG    57.2957795f
#define DT_MIN_S   0.001f   // 低于 1ms 视为重复帧
#define DT_MAX_S   0.050f   // 高于 50ms 视为丢帧，截断避免积分跳变

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static imu_attitude_cfg_t s_cfg;
static imu_att_state_t s_att;
static int64_t s_last_ts_us;

static float wrap_deg(float d)
{
    while (d > 180.0f)  d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

esp_err_t imu_attitude_calibrate(int samples, imu_attitude_cfg_t *out_cfg)
{
    double sx = 0.0, sy = 0.0, sz = 0.0;
    int n = 0;

    for (int i = 0; i < samples; i++) {
        imu_sample_t s;
        if (imu_hal_read(&s) == ESP_OK) {
            sx += s.gx;
            sy += s.gy;
            sz += s.gz;
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(IMU_PERIOD_MS));
    }

    if (n < samples * 3 / 4) {
        ESP_LOGE(TAG, "零偏标定失败：有效帧 %d/%d（I2C 读失败太多）", n, samples);
        return ESP_FAIL;
    }

    out_cfg->gx_bias = (float)(sx / n);
    out_cfg->gy_bias = (float)(sy / n);
    out_cfg->gz_bias = (float)(sz / n);

    ESP_LOGI(TAG, "陀螺零偏标定完成：%d 帧 / 静止 %.1fs → gx=%+.3f gy=%+.3f gz=%+.3f dps",
             n, samples * IMU_PERIOD_MS / 1000.0f,
             out_cfg->gx_bias, out_cfg->gy_bias, out_cfg->gz_bias);
    return ESP_OK;
}

void imu_attitude_init(const imu_attitude_cfg_t *cfg)
{
    portENTER_CRITICAL(&s_lock);
    s_cfg = *cfg;
    memset(&s_att, 0, sizeof(s_att));
    s_last_ts_us = 0;
    portEXIT_CRITICAL(&s_lock);
}

void imu_attitude_zero_yaw(void)
{
    portENTER_CRITICAL(&s_lock);
    s_att.yaw_deg = 0.0f;
    portEXIT_CRITICAL(&s_lock);
}

void imu_attitude_update(const imu_sample_t *s)
{
    // 加速度计解算倾角（仅参考，放在锁外算）
    float roll  = atan2f(s->ay, s->az) * RAD2DEG;
    float horiz = sqrtf(s->ay * s->ay + s->az * s->az);
    float pitch = atan2f(s->ax, horiz) * RAD2DEG;

    portENTER_CRITICAL(&s_lock);

    int64_t ts = s->ts_us;
    float dt = 0.0f;
    if (s_last_ts_us != 0 && ts > s_last_ts_us) {
        dt = (float)(ts - s_last_ts_us) * 1e-6f;
        if (dt < DT_MIN_S) dt = DT_MIN_S;
        if (dt > DT_MAX_S) dt = DT_MAX_S;
    }
    s_last_ts_us = ts;

    // 纯陀螺积分：dps × s = 度
    float gz_corr = s->gz - s_cfg.gz_bias;
    s_att.yaw_deg = wrap_deg(s_att.yaw_deg + gz_corr * dt);
    s_att.gz_dps  = gz_corr;
    s_att.roll_deg  = roll;
    s_att.pitch_deg = pitch;
    s_att.valid = true;

    portEXIT_CRITICAL(&s_lock);
}

bool imu_attitude_get(imu_att_state_t *out)
{
    if (out == NULL) return false;
    portENTER_CRITICAL(&s_lock);
    *out = s_att;
    portEXIT_CRITICAL(&s_lock);
    return out->valid;
}