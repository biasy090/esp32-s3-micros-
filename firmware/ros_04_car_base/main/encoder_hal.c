#include "encoder_hal.h"
#include "car_config.h"

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_check.h"

#define TAG "ENCODER_HAL"

//==================== 板载接口 → 编码器引脚（接口号固定）====================
#define ENC_M1_A    GPIO_NUM_6
#define ENC_M1_B    GPIO_NUM_7
#define ENC_M2_A    GPIO_NUM_47
#define ENC_M2_B    GPIO_NUM_48
#define ENC_M3_A    GPIO_NUM_11
#define ENC_M3_B    GPIO_NUM_12
#define ENC_M4_A    GPIO_NUM_1
#define ENC_M4_B    GPIO_NUM_2

#define PCNT_HIGH_LIMIT     32767
#define PCNT_LOW_LIMIT      -32768
#define GLITCH_NS           1000

static pcnt_unit_handle_t s_units[WHEEL_NUM] = {NULL};
static int32_t s_last_raw[WHEEL_NUM] = {0};

static esp_err_t single_init(pcnt_unit_handle_t *unit, gpio_num_t gpio_a, gpio_num_t gpio_b)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = PCNT_HIGH_LIMIT,
        .low_limit  = PCNT_LOW_LIMIT,
        .flags.accum_count = true,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_cfg, unit), TAG, "pcnt new unit fail");

    pcnt_glitch_filter_config_t filter_cfg = {.max_glitch_ns = GLITCH_NS};
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(*unit, &filter_cfg), TAG, "filter config fail");

    pcnt_chan_config_t chanA_cfg = {.edge_gpio_num = gpio_a, .level_gpio_num = gpio_b};
    pcnt_channel_handle_t ch_a = NULL;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(*unit, &chanA_cfg, &ch_a), TAG, "new chanA fail");

    pcnt_chan_config_t chanB_cfg = {.edge_gpio_num = gpio_b, .level_gpio_num = gpio_a};
    pcnt_channel_handle_t ch_b = NULL;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(*unit, &chanB_cfg, &ch_b), TAG, "new chanB fail");

    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(ch_a,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE), TAG, "ch_a edge action");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(ch_a,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "ch_a level action");

    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(ch_b,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG, "ch_b edge action");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(ch_b,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "ch_b level action");

    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(*unit, PCNT_HIGH_LIMIT), TAG, "add high wp");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(*unit, PCNT_LOW_LIMIT), TAG, "add low wp");

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(*unit), TAG, "unit enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(*unit), TAG, "clear count");
    ESP_RETURN_ON_ERROR(pcnt_unit_start(*unit), TAG, "unit start");
    return ESP_OK;
}

void encoder_hal_init(void)
{
    ESP_ERROR_CHECK(single_init(&s_units[WHEEL_FL], ENC_M1_A, ENC_M1_B));
    ESP_ERROR_CHECK(single_init(&s_units[WHEEL_RL], ENC_M2_A, ENC_M2_B));
    ESP_ERROR_CHECK(single_init(&s_units[WHEEL_FR], ENC_M3_A, ENC_M3_B));
    ESP_ERROR_CHECK(single_init(&s_units[WHEEL_RR], ENC_M4_A, ENC_M4_B));

    for (int i = 0; i < WHEEL_NUM; i++) {
        s_last_raw[i] = 0;
    }
}

int32_t encoder_hal_raw(int idx)
{
    if (idx < 0 || idx >= WHEEL_NUM) return 0;
    int cnt = 0;
    pcnt_unit_get_count(s_units[idx], &cnt);
    return (int32_t)cnt;
}

int32_t encoder_hal_delta_raw(int idx)
{
    if (idx < 0 || idx >= WHEEL_NUM) return 0;
    int32_t now = encoder_hal_raw(idx);
    int32_t delta = now - s_last_raw[idx];
    s_last_raw[idx] = now;
    return delta;
}

void encoder_hal_reset_delta(void)
{
    for (int i = 0; i < WHEEL_NUM; i++) {
        s_last_raw[i] = encoder_hal_raw(i);
    }
}
