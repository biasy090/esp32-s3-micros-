#include "motor_hal.h"
#include "car_config.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "bdc_motor.h"

#define TAG "MOTOR_HAL"

//==================== 硬件参数（只与 PCB 走线有关）====================
#define PWM_FREQ_HZ             25000
#define TIMER_RESOLUTION_HZ     10000000
#define MCPWM_FULL_SCALE        (TIMER_RESOLUTION_HZ / PWM_FREQ_HZ)   // 400

// 板载接口 → H 桥引脚（接口号固定，不随车轮位置变）
#define M1A_PIN     4
#define M1B_PIN     5
#define M2A_PIN     15
#define M2B_PIN     16
#define M3A_PIN     9
#define M3B_PIN     10
#define M4A_PIN     13
#define M4B_PIN     14

// MCPWM 只有 2 个 group，前三个电机共用 group0，第四个单独 group1
#define GROUP_M1    0
#define GROUP_M2    0
#define GROUP_M3    0
#define GROUP_M4    1

static bdc_motor_handle_t s_motors[WHEEL_NUM] = {NULL};
static int s_last_duty[WHEEL_NUM] = {0};

static int clamp_duty(int duty)
{
    if (duty > MOTOR_DUTY_MAX) return MOTOR_DUTY_MAX;
    if (duty < -MOTOR_DUTY_MAX) return -MOTOR_DUTY_MAX;
    return duty;
}

void motor_hal_init(void)
{
    bdc_motor_mcpwm_config_t mcpwm_cfg[2] = {
        {.group_id = 0, .resolution_hz = TIMER_RESOLUTION_HZ},
        {.group_id = 1, .resolution_hz = TIMER_RESOLUTION_HZ},
    };
    bdc_motor_config_t motor_cfgs[WHEEL_NUM] = {
        {.pwm_freq_hz = PWM_FREQ_HZ, .pwma_gpio_num = M1A_PIN, .pwmb_gpio_num = M1B_PIN},
        {.pwm_freq_hz = PWM_FREQ_HZ, .pwma_gpio_num = M2A_PIN, .pwmb_gpio_num = M2B_PIN},
        {.pwm_freq_hz = PWM_FREQ_HZ, .pwma_gpio_num = M3A_PIN, .pwmb_gpio_num = M3B_PIN},
        {.pwm_freq_hz = PWM_FREQ_HZ, .pwma_gpio_num = M4A_PIN, .pwmb_gpio_num = M4B_PIN},
    };
    const int groups[WHEEL_NUM] = {GROUP_M1, GROUP_M2, GROUP_M3, GROUP_M4};

    for (int i = 0; i < WHEEL_NUM; i++) {
        ESP_ERROR_CHECK(bdc_motor_new_mcpwm_device(&motor_cfgs[i], &mcpwm_cfg[groups[i]], &s_motors[i]));
        ESP_ERROR_CHECK(bdc_motor_enable(s_motors[i]));
        s_last_duty[i] = 0;
    }
    ESP_LOGI(TAG, "4 路电机初始化完成，满量程 %d 计数，占空比上限 %d (%.0f%%)",
             MCPWM_FULL_SCALE, MOTOR_DUTY_MAX, 100.0f * MOTOR_DUTY_MAX / MCPWM_FULL_SCALE);
}

void motor_hal_set_duty(int idx, int duty)
{
    if (idx < 0 || idx >= WHEEL_NUM) return;
    duty = clamp_duty(duty);
    s_last_duty[idx] = duty;

    if (duty > 0) {
        bdc_motor_forward(s_motors[idx]);
        bdc_motor_set_speed(s_motors[idx], duty);
    } else if (duty < 0) {
        bdc_motor_reverse(s_motors[idx]);
        bdc_motor_set_speed(s_motors[idx], -duty);
    } else {
        bdc_motor_coast(s_motors[idx]);
    }
}

void motor_hal_stop(int idx, bool brake)
{
    if (idx < 0 || idx >= WHEEL_NUM) return;
    s_last_duty[idx] = 0;
    if (brake) {
        bdc_motor_brake(s_motors[idx]);
    } else {
        bdc_motor_coast(s_motors[idx]);
    }
}

void motor_hal_stop_all(bool brake)
{
    for (int i = 0; i < WHEEL_NUM; i++) {
        motor_hal_stop(i, brake);
    }
}

int motor_hal_get_duty(int idx)
{
    if (idx < 0 || idx >= WHEEL_NUM) return 0;
    return s_last_duty[idx];
}
