#include "battery_guard.h"
#include "battery_mon.h"
#include "buzzer_hal.h"
#include "car_config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TAG "BATT_GUARD"

#define GUARD_TICK_MS       10                      // 任务 tick
#define SAMPLE_EVERY_TICKS  (BATT_SAMPLE_MS / GUARD_TICK_MS)   // 1Hz 采样
#define BEEP_EVERY_TICKS    (BATT_BEEP_PERIOD_MS / GUARD_TICK_MS)

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static battery_guard_snap_t s_snap = {0};

static void guard_task(void *arg)
{
    bool low = false;
    int below_n = 0, above_n = 0;
    uint32_t tick = 0;

    ESP_LOGI(TAG, "guard 武装：警戒 %.2fV / 恢复 %.2fV / 去抖 %d 次 / 图案 %dms 响 %dms",
             BATT_WARN_V, BATT_CLEAR_V, BATT_DEBOUNCE_N,
             BATT_BEEP_PERIOD_MS, BATT_BEEP_ON_MS);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(GUARD_TICK_MS));
        tick++;
        buzzer_hal_handle();

        if (tick % BEEP_EVERY_TICKS == 0 && low) {
            buzzer_hal_beep_ms(BATT_BEEP_ON_MS);
        }

        if (tick % SAMPLE_EVERY_TICKS != 0) {
            continue;
        }

        float v = battery_mon_read();

        // ---- 去抖 + 迟滞状态机 ----
        if (!low) {
            below_n = (v < BATT_WARN_V) ? below_n + 1 : 0;
            above_n = 0;
            if (below_n >= BATT_DEBOUNCE_N) {
                low = true;
                below_n = 0;
                ESP_LOGE(TAG, "低压报警：%.2fV < %.2fV 连续 %d 次，进入 WARN",
                         v, BATT_WARN_V, BATT_DEBOUNCE_N);
            }
        } else {
            above_n = (v > BATT_CLEAR_V) ? above_n + 1 : 0;
            below_n = 0;
            if (above_n >= BATT_DEBOUNCE_N) {
                low = false;
                above_n = 0;
                buzzer_hal_off();
                ESP_LOGI(TAG, "电压恢复：%.2fV > %.2fV 连续 %d 次，解除 WARN",
                         v, BATT_CLEAR_V, BATT_DEBOUNCE_N);
            }
        }

        portENTER_CRITICAL(&s_lock);
        s_snap.volt = v;
        s_snap.low = low;
        s_snap.samples++;
        portEXIT_CRITICAL(&s_lock);
    }
}

void battery_guard_start(void)
{
    buzzer_hal_init();
    xTaskCreatePinnedToCore(guard_task, "batt_guard", 3072, NULL, 4, NULL, 0);
}

void battery_guard_get(battery_guard_snap_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_snap;
    portEXIT_CRITICAL(&s_lock);
}
