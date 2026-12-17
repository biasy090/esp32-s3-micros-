#ifndef BATTERY_GUARD_H
#define BATTERY_GUARD_H

#include <stdbool.h>
#include <stdint.h>

// 电池低压报警（安全层）：1Hz 采样 battery_mon → 去抖+迟滞状态机 → 蜂鸣图案。
// 报警链路 ADC→guard→GPIO 全程不依赖 WiFi/ROS；本模块只在底盘自检成功后被武装。
// 状态唯一写手 = guard 任务；其他任务只允许通过 battery_guard_get() 读快照。
typedef struct {
    float volt;         // 最近一次 1Hz 采样（V）
    bool  low;          // 状态机输出：true = WARN
    uint32_t samples;   // 累计采样次数（用于判断 guard 是否在跑）
} battery_guard_snap_t;

// 武装并启动 guard 任务（内部先 buzzer_hal_init）。只允许调用一次。
void battery_guard_start(void);
// 临界区拷贝快照；未武装时 volt=0/low=false/samples=0
void battery_guard_get(battery_guard_snap_t *out);

#endif
