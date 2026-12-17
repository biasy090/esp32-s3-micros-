#include "battery_mon.h"
#include "car_config.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

#define TAG "BATTERY"

//==================== 硬件参数（沿用 test_05 实测值）====================
#define ADC_UNIT_BAT        ADC_UNIT_1
#define ADC_CHAN_BAT        ADC_CHANNEL_2      // GPIO3
#define ADC_ATTEN_BAT       ADC_ATTEN_DB_11    // 量程 0~3.9V
#define VOLTAGE_COEFF       BATTERY_COEFF     // 由 car_config.h 统一给，实测校准值

#define SAMPLE_TIMES        8                  // 多次采样取平均，压掉 ADC 噪声

static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t         s_cali = NULL;

bool battery_mon_init(void)
{
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = ADC_UNIT_BAT,
    };
    if (adc_oneshot_new_unit(&init_cfg, &s_adc) != ESP_OK) {
        ESP_LOGE(TAG, "ADC 单元初始化失败");
        return false;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten    = ADC_ATTEN_BAT,
    };
    if (adc_oneshot_config_channel(s_adc, ADC_CHAN_BAT, &chan_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "ADC 通道配置失败");
        return false;
    }

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_BAT,
        .chan     = ADC_CHAN_BAT,
        .atten    = ADC_ATTEN_BAT,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) != ESP_OK) {
        ESP_LOGW(TAG, "ADC 校准失败，读数可能有偏差");
        s_cali = NULL;
    }

    // 打一次原始值，方便判断是“真亏电”还是“分压/接地有问题”
    int raw = 0, mv = 0;
    if (adc_oneshot_read(s_adc, ADC_CHAN_BAT, &raw) == ESP_OK) {
        if (s_cali != NULL) adc_cali_raw_to_voltage(s_cali, raw, &mv);
        ESP_LOGI(TAG, "ADC 自检：raw=%d 引脚电压=%d mV → 电池 %.2f V",
                 raw, mv, battery_mon_read());
    }
    return true;
}

float battery_mon_read(void)
{
    if (s_adc == NULL) return 0.0f;

    int sum_mv = 0;
    int ok = 0;
    for (int i = 0; i < SAMPLE_TIMES; i++) {
        int raw = 0;
        int mv  = 0;
        if (adc_oneshot_read(s_adc, ADC_CHAN_BAT, &raw) != ESP_OK) continue;
        if (s_cali != NULL) {
            if (adc_cali_raw_to_voltage(s_cali, raw, &mv) != ESP_OK) continue;
        } else {
            mv = (int)((float)raw * 3900.0f / 4095.0f);   // 无校准粗算
        }
        sum_mv += mv;
        ok++;
    }
    if (ok == 0) return 0.0f;
    return (float)sum_mv / ok / 1000.0f * VOLTAGE_COEFF;
}
