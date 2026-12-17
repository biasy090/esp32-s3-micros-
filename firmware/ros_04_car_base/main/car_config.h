#pragma once

//==================== 板载接口 ↔ 物理车轮 ====================
// 2026-11-27 按官方推荐重排排线后的对应关系（接口与车轮一一对应，不能再靠注释记）：
//   Motor1 = 左前 FL    Motor2 = 左后 RL
//   Motor3 = 右前 FR    Motor4 = 右后 RR
// 数组下标直接用位置枚举，谁插哪个口子在 motor_hal/encoder_hal 里按同一下标取引脚。
#define WHEEL_FL    0
#define WHEEL_RL    1
#define WHEEL_FR    2
#define WHEEL_RR    3
#define WHEEL_NUM   4

//==================== 底盘几何（2026-11-27 用户实测）====================
// 实测原始数据：轮宽 3.0cm；左右轮内侧间距 12.5~12.7cm（取中值 12.6）；前后传动轴距 14.5cm
// 轮距 = 内侧间距 + 一个轮宽 = 12.6 + 3.0 = 15.6cm（中心到中心）
#define WHEEL_BASE_M        0.145f  // 轴距：前后轮中心距离（= 传动轴距）
#define TRACK_WIDTH_M       0.156f  // 轮距：左右轮中心距离
#define WHEEL_WIDTH_M       0.030f  // 麦轮宽度（仅记录，几何换算已折算进轮距）
#define HALF_WHEEL_BASE     (WHEEL_BASE_M / 2.0f)    // B
#define HALF_TRACK_WIDTH    (TRACK_WIDTH_M / 2.0f)   // A
#define ROBOT_APB           (HALF_WHEEL_BASE + HALF_TRACK_WIDTH)

//==================== 装配不对称补偿（2026-11-29 用户实测）====================
// 中轴到左轮比到右轮远 3mm：左半轮距 79.5mm / 右半轮距 76.5mm（和仍 156mm）。
// 自转力臂按轮取值，不再用统一 APB；正解 wz 用四力臂之和归一。
#define HALF_TRACK_LEFT_M   0.0795f
#define HALF_TRACK_RIGHT_M  0.0765f
#define TURN_LEVER_FL       (HALF_WHEEL_BASE + HALF_TRACK_LEFT_M)
#define TURN_LEVER_RL       (HALF_WHEEL_BASE + HALF_TRACK_LEFT_M)
#define TURN_LEVER_FR       (HALF_WHEEL_BASE + HALF_TRACK_RIGHT_M)
#define TURN_LEVER_RR       (HALF_WHEEL_BASE + HALF_TRACK_RIGHT_M)
#define TURN_LEVER_SUM      (TURN_LEVER_FL + TURN_LEVER_RL + TURN_LEVER_FR + TURN_LEVER_RR)

//==================== 电机/编码器机械参数 ====================
#define ENCODER_PULSE_PER_ROUND 1040                         // 13线 × 4倍频 × 20减速比
#define WHEEL_RADIUS_M          0.030f                       // 麦轮实测直径 6cm
#define WHEEL_CIRCLE            (2.0f * 3.1415926f * WHEEL_RADIUS_M)
#define PULSE_PER_METER         (ENCODER_PULSE_PER_ROUND / WHEEL_CIRCLE)   // 脉冲/米

//==================== 电源读数（2026-11-27 三轮日志交叉验证后定案）====================
// 分压系数就是官方 4.03 = (10K+3.3K)/3.3K，此前改成 6.20 是误校准：
//   故障期间引脚 1215mV × 4.03 = 4.90V —— 那是 USB 5V 经二极管回灌的轨电压（电池没接通板子）
//   修好后引脚 1858mV × 4.03 = 7.49V —— 与万用表 7.5V 完全一致
// 教训：ADC 读的是“板内电源轨”，不是电池端子；两者不一致说明供电通路断了，而不是系数错了。
#define BATTERY_COEFF       4.03f
#define BATTERY_MIN_RUN_V   6.6f    // 2S 低于此值说明电池没接通或亏电，先查供电通路
#define BATTERY_IGNORE_GATE 0       // 1 = 忽略低压警告

//==================== 低压蜂鸣报警（2026-11-29 用户拍板 5.8V 折中警戒线）====================
// 只报警不干预运动；guard 仅在底盘自检成功（探针四轮转起来=电池真接通）后武装，
// 避免电池未插时 USB 回灌轨 ≈4.9V 被误判成亏电（同源教训见上）。
#define BATT_WARN_V         5.8f    // 警戒线：连续越线进 WARN
#define BATT_CLEAR_V        6.1f    // 迟滞恢复线：防 5.8 附近抖动来回响
#define BATT_DEBOUNCE_N     3       // 连续 3 次 1Hz 采样越线才切换（吸收瞬时负载压降）
#define BATT_SAMPLE_MS      1000    // 采样周期
#define BATT_BEEP_PERIOD_MS 2000    // WARN 图案：每 2s
#define BATT_BEEP_ON_MS     100     // 响 100ms

//==================== 控制周期 ====================
#define SPEED_PERIOD_MS     10
#define SPEED_PERIOD_S      (SPEED_PERIOD_MS / 1000.0f)
#define IMU_PERIOD_MS       10
#define TELEM_PERIOD_MS     100

//==================== 极性（硬件事实，改线才动）====================
// MOTOR_SIGN[i]：该接口给 +占空比时，车轮是否物理向前
//   +1 = 正占空比 → 车轮前进
//   -1 = 正占空比 → 车轮后退（需要软件取反）
// 当前装法：左轮接在桥臂极性正常的 M1/M2 上，齿轮箱镜像叠加后 +占空比是后退，故取 -1
#define MOTOR_SIGN  { -1.0f, -1.0f, +1.0f, +1.0f }   // FL, RL, FR, RR
