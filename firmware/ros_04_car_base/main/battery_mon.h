#ifndef BATTERY_MON_H
#define BATTERY_MON_H

#include <stdbool.h>

// 电池电压监测（HAL 层）：GPIO3 = ADC1_CH2，板载 10K/3.3K 分压
bool  battery_mon_init(void);
// 返回电池电压（V）；未初始化成功返回 0
float battery_mon_read(void);

#endif
