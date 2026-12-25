#include "speed_loop.h"
#include "motor_hal.h"
#include "encoder_hal.h"
#include "odom.h"
#include "chassis_ctrl.h"
#include "imu_attitude.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "pid_ctrl.h"

#define TAG "SPEED_LOOP"

//==================== 安全看门狗（本地兜底）====================
// 独立于 micro-ROS 任务：cmd_vel 回调只负责喂狗，判断放在 10ms 实时任务 speed_task。
// 即使 gateway 崩溃、agent 被杀、WiFi 断开、micro-ROS 任务卡死，本任务仍会刹车。
#define CMD_WATCHDOG_MS     300U   // 超过这么久没收到 cmd_vel → 本地刹车（与 main.c 超时一致）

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

// 实测速度的 50ms 滑窗平均（5 个 10ms 周期）：
//   10ms 周期只有 ~11 个脉冲，单周期读数受脉冲量化和调度抖动影响很大；
//   内环 PID 仍用原始脉冲（不加滞后），仅 对外报告/里程计/外环 用滑窗平均。
#define MEAS_WIN_CYCLES      5

static const float k_sign_mot[WHEEL_NUM] = MOTOR_SIGN;
static const char *const k_wheel_name[WHEEL_NUM] = {"FL左前", "RL左后", "FR右前", "RR右后"};

static pid_ctrl_block_handle_t s_pid[WHEEL_NUM];
static float   s_sign_enc[WHEEL_NUM];
static float   s_target_mps[WHEEL_NUM];   // ramp 后的当周期目标
static volatile float s_measured[WHEEL_NUM];
static volatile int   s_duty[WHEEL_NUM];
static volatile bool  s_enabled = false;
static volatile bool  s_fault = false;
static volatile bool  s_origin_reset_req = false;   // 待执行的原点重置（由 speed_task 消费）
static volatile uint32_t s_last_kick_ms = 0;        // 最近一次收到 cmd_vel 的毫秒时间戳（单写单读，32 位对齐）
static volatile bool  s_kick_valid = false;         // 上电后是否收到过 cmd_vel
static float   s_meas_hist[WHEEL_NUM][MEAS_WIN_CYCLES];
static float   s_meas_sum[WHEEL_NUM];
static int     s_meas_idx = 0;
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
        s_measured[i] = 0.0f;
        s_duty[i] = 0;
        s_stall_ms[i] = 0;
        s_sat_ms[i] = 0;
    }

    encoder_hal_reset_delta();
    memset(s_meas_hist, 0, sizeof(s_meas_hist));
    memset(s_meas_sum, 0, sizeof(s_meas_sum));
    s_meas_idx = 0;
    s_kick_valid = false;
    s_last_kick_ms = 0;
    s_fault = false;
    s_enabled = false;
    odom_reset();          // 每次上电自检从头计里程
    chassis_ctrl_reset();  // 外环积分清零、航向基准对齐当前车头

    xTaskCreatePinnedToCore(speed_task, "speed_task", 4096, NULL, 12, NULL, 1);
    ESP_LOGI(TAG, "速度闭环已启动：周期 %dms，PPM=%.0f 脉冲/米", SPEED_PERIOD_MS, PULSE_PER_METER);
    return ESP_OK;
}

static void speed_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_us = 0;
    for (;;) {
        // ---- 0) 延迟原点重置：把“当前车头朝向”定为 0°，里程计清零 ----
        // 上电自检转轮子 / 人工把车搬上放下都会改变车头朝向，所以真正的原点
        // 放在“收到第一条运动指令”这一刻，在 speed_task 上下文里一次性完成。
        if (s_origin_reset_req) {
            s_origin_reset_req = false;
            imu_attitude_zero_yaw();   // 陀螺积分 yaw 归 0
            odom_reset();              // x/y/yaw/编码器 yaw 全清
            chassis_ctrl_reset();      // 外环积分清零、航向保持基准对齐 0°
            last_us = 0;               // 丢掉跨重置的 dt，避免第一周期拿旧时间戳积分
            ESP_LOGI(TAG, "原点重置：以当前车头为 0°，航向/里程计已清零");
        }

        // 用实际时间戳算 dt（任务抖动不会积累成里程计误差）
        int64_t now_us = esp_timer_get_time();
        float dt_s = (last_us == 0) ? 0.0f : (float)(now_us - last_us) * 1e-6f;
        last_us = now_us;

        // ---- 0.5) 本地安全看门狗（L0，独立于 micro-ROS 任务）----
        // 无符号减法天然处理 49.7 天回绕；只要使能且超时没喂狗就本地刹车。
        {
            uint32_t now_ms = (uint32_t)(now_us / 1000);
            bool link_lost = (!s_kick_valid) ||
                             ((uint32_t)(now_ms - s_last_kick_ms) > CMD_WATCHDOG_MS);
            if (s_enabled && link_lost) {
                speed_loop_stop(true);   // s_enabled=false + 目标清零 + 刹车
                ESP_LOGW(TAG, "指令看门狗：超过 %u ms 未收到 cmd_vel，本地刹车", (unsigned)CMD_WATCHDOG_MS);
            }
        }

        // ---- 1) 每轮读编码器 → 实测线速度（50ms 滑窗平均，抗 10ms 量化/抖动）----
        int32_t raw[WHEEL_NUM];
        for (int i = 0; i < WHEEL_NUM; i++) {
            raw[i] = encoder_hal_delta_raw(i);
            s_meas_sum[i] -= s_meas_hist[i][s_meas_idx];
            s_meas_hist[i][s_meas_idx] = (float)raw[i];
            s_meas_sum[i] += (float)raw[i];
            s_measured[i] = s_sign_enc[i] * (s_meas_sum[i] / MEAS_WIN_CYCLES) / PULSE_PER_PERIOD;
        }
        s_meas_idx = (s_meas_idx + 1) % MEAS_WIN_CYCLES;

        // ---- 2) 里程计（10ms 中点法积分）----
        odom_update((const float *)s_measured, dt_s);

        // ---- 3) 车体外环：航向保持 + 速度 PI 修正 → 四轮目标 ----
        float wheel_cmd[WHEEL_NUM] = {0};
        if (s_enabled) {
            chassis_ctrl_step(dt_s, wheel_cmd);
        } else {
            // 停机期间积分清零、航向基准跟随当前车头
            chassis_ctrl_reset();
        }

        // ---- 4) 逐轮内环：ramp + 死区前馈 + 增量 PID + 保护 ----
        for (int i = 0; i < WHEEL_NUM; i++) {
            if (!s_enabled) {
                // 停机由 stop()/探针 统一下发刹车，本任务不再每周期改写（否则刹车被打回滑行）
                s_duty[i] = 0;
                s_stall_ms[i] = 0;
                s_sat_ms[i] = 0;
                continue;
            }

            float mps = s_measured[i];

            // ---- 目标斜率 ramp：四轮同步爬升，消起步异步偏航 ----
            float d = wheel_cmd[i] - s_target_mps[i];
            if (d > SLEW_STEP) d = SLEW_STEP;
            if (d < -SLEW_STEP) d = -SLEW_STEP;
            s_target_mps[i] += d;

            float target_pulse = s_target_mps[i] * PULSE_PER_PERIOD;
            float meas_pulse = s_sign_enc[i] * (float)raw[i];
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

void speed_loop_set_running(bool run)
{
    if (s_fault) return;
    if (!run) {
        s_enabled = false;
        return;
    }
    if (!s_enabled) {
        // 停机→起步的边沿：清 ramp 与保护计时，重置编码器增量基准
        for (int i = 0; i < WHEEL_NUM; i++) {
            s_target_mps[i] = 0.0f;
            s_stall_ms[i] = 0;
            s_sat_ms[i] = 0;
        }
        encoder_hal_reset_delta();
        s_enabled = true;
    }
}

void speed_loop_stop(bool brake)
{
    s_enabled = false;
    for (int i = 0; i < WHEEL_NUM; i++) {
        s_target_mps[i] = 0.0f;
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

void speed_loop_reset_origin(void)
{
    // 只置标志，真正的清零在下一次 speed_task（10ms 内）里做，
    // 保证和 odom_update / chassis_ctrl_step 在同一个任务上下文里顺序执行。
    s_origin_reset_req = true;
}

void speed_loop_kick(void)
{
    // 在 cmd_vel 回调（core0）里调用；speed_task（core1）读，32 位对齐访问无需临界区
    s_last_kick_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_kick_valid = true;
}
