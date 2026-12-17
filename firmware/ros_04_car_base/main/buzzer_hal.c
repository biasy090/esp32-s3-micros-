#include "buzzer_hal.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define TAG "BUZZER"

static uint16_t s_remain_ticks = 0;   // 剩余响铃 tick 数（0=停）
static bool s_on = false;

static void set_level(bool on)
{
    s_on = on;
    gpio_set_level(BEEP_GPIO, on ? BEEP_ACTIVE_LEVEL : !BEEP_ACTIVE_LEVEL);
}

void buzzer_hal_init(void)
{
    gpio_config_t io_conf = {0};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << BEEP_GPIO);
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);
    s_remain_ticks = 0;
    set_level(false);
    ESP_LOGI(TAG, "蜂鸣器就绪 GPIO%d（有源，高电平响）", BEEP_GPIO);
}

void buzzer_hal_on(void)
{
    s_remain_ticks = 0;
    set_level(true);
}

void buzzer_hal_off(void)
{
    s_remain_ticks = 0;
    set_level(false);
}

void buzzer_hal_beep_ms(uint16_t ms)
{
    if (ms == 0) {
        buzzer_hal_off();
        return;
    }
    if (ms < BEEP_TICK_MS) ms = BEEP_TICK_MS;
    if (ms > 10000) ms = 10000;
    s_remain_ticks = (uint16_t)(ms / BEEP_TICK_MS);
    set_level(true);
}

void buzzer_hal_handle(void)
{
    if (s_remain_ticks > 0) {
        s_remain_ticks--;
        if (s_remain_ticks == 0) {
            set_level(false);
        }
    }
}

bool buzzer_hal_is_on(void)
{
    return s_on;
}
