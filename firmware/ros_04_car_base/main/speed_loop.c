#include "speed_loop.h"
#include "motor_hal.h"
#include "encoder_hal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "pid_ctrl.h"

#define TAG "SPEED_LOOP"

//==================== PID 参数（沿用 test_08 整定值）====================
#define PID_KP      1.2f
#define PID_KI      0.3f
#define PID_KD      0.15f

//==================== 死区前馈 ====================
// 实测：40% 占空比轮子完全不动，60% 才起步 → 死区在这之间，很宽
// 所以 PID 只做微调（±TRIM_MAX），主体由前馈给，否则低速目标永远推不动
// 2026-11-29 落地实测：TRIM_MAX 曾误设为全量程 300，PID 在前馈之上摆满幅
// 顶到上限形成 bang-bang 极限环（0.6 档 ±12% 振荡）→ 收回微调语义 120。
#define TRIM_MAX        120.0f
#define FF_MIN_MPS      0.03f   // 目标太小时不投前馈
#define FF_GAIN         0.85f   // 起步占空比比持续转动略高，前馈取 85% 避免顶过头

//==================== 目标斜率 ramp ====================
// 落地实测：阶跃前馈下四轮静摩擦不一致 → 起步 200ms 内异步 → 偏航踢一下。
// 目标按固定斜率爬升，四轮同步 ramps，PID 有时间逐轮补偿静摩擦差。
#define SLEW_MPS2       1.5f    // m/s^2：0.6 档约 400ms 爬满
#define SLEW_STEP       (SLEW_MPS2 * SPEED_PERIOD_S)

//==================== 死区标定参数 ====================
#define DZ_RAMP_START   60      // 起始占空比（约 15%）
#define DZ_RAMP_STEP    20      // 每级递增
#define DZ_DWELL_MS     140     // 每级驻留时间（够轮子起动）
#define DZ_COAST_MS     150     // 每级后滑行，清掉残余转动
#define DZ_MIN_COUNTS   8       // 一级内计数超过它就算“转起来了”

//==================== 保护门限 ====================
// 卡死判据：只在目标较大时生效，低速起步靠死区前馈，不在这里误杀
#define STALL_TARGET_MPS    0.20f
#define STALL_MEAS_MPS      0.02f
#define STALL_MS            800

// 饱和：占空比顶到上限且误差仍很大 → 符号反了（正反馈）或负载异常
#define SAT_ERR_PULSE       20.0f
#define SAT_MS              600

// 脉冲换算：m/s → 每控制周期的脉冲数
#define PULSE_PER_PERIOD     (PULSE_PER_METER * SPEED_PERIOD_S)

static const float k_sign_mot[WHEEL_NUM] = MOTOR_SIGN;
static const char *const k_wheel_name[WHEEL_NUM] = {"FL左前", "RL左后", "FR右前", "RR右后"};

static pid_ctrl_block_handle_t s_pid[WHEEL_NUM];
static float   s_sign_enc[WHEEL_NUM];
static float   s_target_mps[WHEEL_NUM];   // ramp 后的当周期目标
static float   s_cmd_target[WHEEL_NUM];   // 上层下发的最终目标
static volatile float s_measured[WHEEL_NUM];
static volatile int   s_duty[WHEEL_NUM];
static volatile bool  s_enabled = false;
static volatile bool  s_fault = false;
static char    s_fault_msg[48] = "";

static int s_stall_ms[WHEEL_NUM];
static int s_sat_ms[WHEEL_NUM];
static float s_dz[WHEEL_NUM];      // 每轮实测起步占空比（死区）

static void speed_task(void *arg);

static void raise_fault(const char *msg)
{
    if (s_fault) return;
    snprintf(s_fault_msg, sizeof(s_fault_msg), "%s", msg);
    s_fault = true;
    s_enabled = false;
    motor_hal_stop_all(true);
    ESP_LOGE(TAG, "保护触发：%s，已刹车并锁存", msg);
}

esp_err_t speed_loop_calibrate_deadzone(float out_dz[WHEEL_NUM])
{
    ESP_LOGI(TAG, "========== 死区标定：逐轮从 %d 递进到 %d，找起步占空比 ==========",
             DZ_RAMP_START, MOTOR_DUTY_MAX);

    for (int i = 0; i < WHEEL_NUM; i++) {
        int found_duty = 0;

        for (int d = DZ_RAMP_START; d <= MOTOR_DUTY_MAX; d += DZ_RAMP_STEP) {
            motor_hal_stop_all(true);
            vTaskDelay(pdMS_TO_TICKS(DZ_COAST_MS));

            int32_t c0 = encoder_hal_raw(i);
            motor_hal_set_duty(i, (int)(k_sign_mot[i] * (float)d));   // 始终测“前进”方向
            vTaskDelay(pdMS_TO_TICKS(DZ_DWELL_MS));
            motor_hal_stop(i, true);
            int32_t c1 = encoder_hal_raw(i);

            int32_t delta = c1 - c0;
            if (labs((long)delta) >= DZ_MIN_COUNTS) {
                found_duty = d;
                break;
            }
        }

        s_dz[i] = (float)found_duty;
        out_dz[i] = s_dz[i];
        ESP_LOGI(TAG, "  %-6s 起步占空比 %3d (%2.0f%%)  %s",
                 k_wheel_name[i], found_duty, 100.0f * found_duty / 400.0f,
                 (found_duty == 0) ? "← 直到上限也不转，检查电池/接线" : "");
    }

    motor_hal_stop_all(true);
    vTaskDelay(pdMS_TO_TICKS(300));
    return ESP_OK;
}

esp_err_t speed_loop_init(const float enc_sign[WHEEL_NUM])
{
    pid_ctrl_parameter_t param = {
        .kp = PID_KP, .ki = PID_KI, .kd = PID_KD,
        .cal_type = PID_CAL_TYPE_INCREMENTAL,
        .max_output = (float)TRIM_MAX, .min_output = -(float)TRIM_MAX,
        .max_integral = (float)TRIM_MAX, .min_integral = -(float)TRIM_MAX,
    };
    pid_ctrl_config_t cfg = { .init_param = param };

    for (int i = 0; i < WHEEL_NUM; i++) {
        esp_err_t err = pid_new_control_block(&cfg, &s_pid[i]);
        if (err != ESP_OK) return err;
        s_sign_enc[i] = enc_sign[i];
        s_target_mps[i] = 0.0f;
        s_cmd_target[i] = 0.0f;
        s_measured[i] = 0.0f;
        s_duty[i] = 0;
        s_stall_ms[i] = 0;
        s_sat_ms[i] = 0;
    }

    encoder_hal_reset_delta();
    s_fault = false;
    s_enabled = false;

    xTaskCreatePinnedToCore(speed_task, "speed_task", 4096, NULL, 12, NULL, 1);
    ESP_LOGI(TAG, "速度闭环已启动：周期 %dms，PPM=%.0f 脉冲/米", SPEED_PERIOD_MS, PULSE_PER_METER);
    return ESP_OK;
}

static void speed_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        for (int i = 0; i < WHEEL_NUM; i++) {
            int32_t raw_delta = encoder_hal_delta_raw(i);
            float mps = s_sign_enc[i] * (float)raw_delta / PULSE_PER_PERIOD;
            s_measured[i] = mps;

            if (!s_enabled) {
                // 停机由 stop()/探针 统一下发刹车，本任务不再每周期改写（否则刹车被打回滑行）
                s_duty[i] = 0;
                s_stall_ms[i] = 0;
                s_sat_ms[i] = 0;
                continue;
            }

            // ---- 目标斜率 ramp：四轮同步爬升，消起步异步偏航 ----
            float d = s_cmd_target[i] - s_target_mps[i];
            if (d > SLEW_STEP) d = SLEW_STEP;
            if (d < -SLEW_STEP) d = -SLEW_STEP;
            s_target_mps[i] += d;

            float target_pulse = s_target_mps[i] * PULSE_PER_PERIOD;
            float meas_pulse = s_sign_enc[i] * (float)raw_delta;
            float err = target_pulse - meas_pulse;

            // ---- 死区前馈：只用“起步占空比”把死区顶过去，剩下的交给 PID ----
            float ff = 0.0f;
            float target_mps = s_target_mps[i];
            if (fabsf(target_mps) > FF_MIN_MPS && s_dz[i] > 0.0f) {
                float need = FF_GAIN * s_dz[i];
                ff = (target_mps > 0.0f) ? need : -need;
            }

            // ---- PID 只输出微调量（±TRIM_MAX）----
            float trim = 0.0f;
            pid_compute(s_pid[i], err, &trim);

            float total = ff + trim;
            if (total > (float)MOTOR_DUTY_MAX)  total = (float)MOTOR_DUTY_MAX;
            if (total < -(float)MOTOR_DUTY_MAX) total = -(float)MOTOR_DUTY_MAX;

            int duty = (int)lroundf(k_sign_mot[i] * total);
            s_duty[i] = duty;
            motor_hal_set_duty(i, duty);

            // ---- 卡死判据 ----
            if (fabsf(s_target_mps[i]) > STALL_TARGET_MPS && fabsf(mps) < STALL_MEAS_MPS) {
                if (++s_stall_ms[i] >= STALL_MS) {
                    char buf[48];
                    snprintf(buf, sizeof(buf), "轮%d 目标%.2f 实测%.2f 卡死", i, s_target_mps[i], mps);
                    raise_fault(buf);
                }
            } else {
                s_stall_ms[i] = 0;
            }

            // ---- 正反馈判据：占空比顶格但误差不收敛 ----
            if (abs(duty) >= MOTOR_DUTY_MAX - 2 && fabsf(err) > SAT_ERR_PULSE) {
                if (++s_sat_ms[i] >= SAT_MS) {
                    char buf[48];
                    snprintf(buf, sizeof(buf), "轮%d 占空比饱和 err=%.0f", i, err);
                    raise_fault(buf);
                }
            } else {
                s_sat_ms[i] = 0;
            }
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SPEED_PERIOD_MS));
    }
}

void speed_loop_set_target(const float wheel_target[WHEEL_NUM])
{
    if (s_fault) return;
    for (int i = 0; i < WHEEL_NUM; i++) {
        // 该组件没有 reset 接口，只能靠“微调量限幅 ±TRIM_MAX”把历史状态压住
        s_cmd_target[i] = wheel_target[i];
        s_stall_ms[i] = 0;
        s_sat_ms[i] = 0;
    }
    encoder_hal_reset_delta();
    s_enabled = true;
}

void speed_loop_stop(bool brake)
{
    s_enabled = false;
    for (int i = 0; i < WHEEL_NUM; i++) {
        s_target_mps[i] = 0.0f;
        s_cmd_target[i] = 0.0f;
    }
    motor_hal_stop_all(brake);
}

void speed_loop_clear_fault(void)
{
    if (!s_fault) return;
    s_fault = false;
    s_fault_msg[0] = '\0';
    for (int i = 0; i < WHEEL_NUM; i++) {
        s_stall_ms[i] = 0;
        s_sat_ms[i] = 0;
    }
    ESP_LOGW(TAG, "保护锁存已人工清除（障碍仍在会重新锁存）");
}

void speed_loop_get(speed_status_t *st)
{
    if (st == NULL) return;
    for (int i = 0; i < WHEEL_NUM; i++) {
        st->target[i] = s_target_mps[i];
        st->measured[i] = s_measured[i];
        st->duty[i] = s_duty[i];
    }
    st->enabled = s_enabled;
    st->fault = s_fault;
    snprintf(st->fault_msg, sizeof(st->fault_msg), "%s", s_fault_msg);
}
