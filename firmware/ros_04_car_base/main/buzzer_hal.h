#ifndef BUZZER_HAL_H
#define BUZZER_HAL_H

#include <stdint.h>
#include <stdbool.h>

// 蜂鸣器（HAL 层）：板载有源蜂鸣器，GPIO46，高电平响、低电平停（官方《驱动蜂鸣器》例程）
// 与官方 beep 组件的偏离：不自己开任务，handle() 由上层 10ms tick 调用，
// 保证蜂鸣器唯一写手 = 调用 handle 的那个任务（本项目为 battery_guard 任务）。
#define BEEP_GPIO           46
#define BEEP_ACTIVE_LEVEL   1
#define BEEP_TICK_MS        10      // handle() 的调用周期

void buzzer_hal_init(void);
void buzzer_hal_on(void);
void buzzer_hal_off(void);
// 响 ms 毫秒后自动关（ms<10 按 10 计，上限 10000）；ms=0 立即关
void buzzer_hal_beep_ms(uint16_t ms);
// 每 BEEP_TICK_MS 调一次：递减定时、到点自动关
void buzzer_hal_handle(void);
bool buzzer_hal_is_on(void);

#endif
