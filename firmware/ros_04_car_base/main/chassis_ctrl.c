#include "chassis_ctrl.h"
#include "kinematics.h"
#include "odom.h"

#include <math.h>

//==================== 车体速度 PI（外环）====================
// 内环（单轮速度环）已经把“轮子转多快”做准了；外环只修正残余：
//   轮子打滑/负载变化/电池压降带来的车速偏差，以及“说 0.2 m/s 就跑到 0.2 m/s”。
// 整定偏保守：估算穿越频率约 0.6~1.2 rad/s，相位裕度留够，避免和 10ms 内环/60ms 测量滤波打架
#define VEL_KP_VXY      0.35f   // 速度误差 1 m/s → 0.35 m/s 修正量（2026-12-24 二版：原 0.8 在起步瞬态过冲后
                                //   与内环+60ms 低通构成 ~0.5s 周期的振荡，下调阻尼更大）
#define VEL_KI_VXY      1.2f    // 1/s（原 3.0，同样下调，稳态修正交给它慢慢补）
#define VEL_KP_WZ       0.30f
#define VEL_KI_WZ       1.2f
#define CORR_MAX_VXY    0.15f   // 速度修正限幅 m/s（最多把指令往外顶 0.15）
#define CORR_MAX_WZ     0.50f   // rad/s

//==================== 航向保持 ====================
// 2026-12-24 三版：Kp 1.2 太弱——横移时麦轮侧滑持续给车头一个偏航扰动，
//   纯 P 的稳态误差 = 扰动/Kp ≈ 2°，0.5m 横移就会带来 ~1.5cm 的前后偏移；
//   且小纠偏量（<0.02 m/s 轮速差）会被内环脉冲量化/死区吃掉。
//   处理：Kp 1.2→3.0 缩短回正时间，再加小的积分项慢慢积累出差速消除稳态偏角。
#define WZ_CMD_EPS      0.02f   // |wz 指令| 小于它视为“没在主动转向”，启用航向保持
#define YAW_KP          3.0f    // rad/s per rad：航向误差 2°(0.035rad) → 0.105 rad/s
#define YAW_KI          2.0f    // 1/s：积分消除横移等持续扰动下的稳态偏角
#define YAW_I_MAX       0.30f   // 积分项输出限幅 rad/s（抗饱和）
#define YAW_WZ_MAX      0.60f   // 航向保持最大纠偏角速度 rad/s
#define YAW_DEADBAND    0.003f  // rad≈0.17°，死区内不纠偏，避免静止抖动

//==================== 测量低通 ====================
// 编码器 10ms 量化：1 个脉冲 ≈ 0.018 m/s，直接用会让修正量抖动
#define MEAS_TAU_S      0.04f   // 原 0.06，缩短一点减小相位滞后

//==================== 起步门控（连续权重 soft gate）====================
// 起步瞬间：指令从 0 跳到 0.2，而实测经过“内环响应 + 60ms 低通”要 ~0.2s 才跟上，
// 这 0.2s 里误差一直是满的 → 外环 P/I 一上来就把目标抬高 / 积分顶满，落地表现为“一起步先窜”。
// 处理：按“实测/指令”算连续权重 w：< 70% 时 w=0（纯内环 ramp），70%~90% 线性淡入，>90% 时 w=1（外环全权）。
// 积分按 w 渐进积累，修正量 = w × PI 输出 —— 没有离散开关，天然无边界抖振/无切换台阶。
#define START_GATE_LO      0.70f   // 低于此比例：外环完全退出
#define START_GATE_HI      0.90f   // 高于此比例：外环完全接管
#define START_GATE_CMD_MIN 0.02f   // 指令太小不参与门控（避免除小数放大噪声）

//==================== 输出限幅 ====================
#define WHEEL_CMD_MAX   0.70f   // 单轮目标速度上限 m/s

static float s_vx_cmd, s_vy_cmd, s_wz_cmd;   // ROS 任务写，speed_task 读
static float s_i_vx, s_i_vy, s_i_wz;         // 积分状态
static float s_i_yaw;                        // 航向保持积分输出（rad/s，含限幅）
static float s_yaw_ref;                      // 航向保持基准（rad）
static bool  s_ref_init;
static float s_f_vx, s_f_vy, s_f_wz;         // 低通后的实测车体速度
static bool  s_f_init;

static float clampf(float v, float lim)
{
    if (v > lim) return lim;
    if (v < -lim) return -lim;
    return v;
}

static float wrap_pi(float a)
{
    while (a > (float)M_PI)  a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

// 起步门控权重：0 = 纯内环（加速段），1 = 外环全权（稳态），中间线性淡入
static float gate_weight(float cmd, float meas)
{
    float a = fabsf(cmd);
    if (a < START_GATE_CMD_MIN) return 1.0f;            // 指令太小不门控
    if (meas * cmd <= 0.0f) return 0.0f;                // 反向/静止：还在加速段，权重 0
    float r = fabsf(meas) / a;                          // 实测/指令 比例
    float w = (r - START_GATE_LO) / (START_GATE_HI - START_GATE_LO);
    if (w < 0.0f) w = 0.0f;
    if (w > 1.0f) w = 1.0f;
    return w;
}

void chassis_ctrl_reset(void)
{
    s_i_vx = s_i_vy = s_i_wz = 0.0f;
    s_i_yaw = 0.0f;

    odom_state_t od;
    odom_get(&od);
    // 停机期间基准一直跟着当前车头 → 下次起步从“现在这个朝向”开始保持
    s_yaw_ref = od.yaw;
    s_ref_init = true;
    s_f_vx = od.vx;
    s_f_vy = od.vy;
    s_f_wz = od.wz;
    s_f_init = true;
}

void chassis_ctrl_set_cmd(float vx, float vy, float wz)
{
    s_vx_cmd = vx;
    s_vy_cmd = vy;
    s_wz_cmd = wz;
}

void chassis_ctrl_step(float dt_s, float wheel_target[WHEEL_NUM])
{
    odom_state_t od;
    odom_get(&od);

    if (!s_ref_init) {
        s_yaw_ref = od.yaw;
        s_ref_init = true;
    }

    // ---- 实测车体速度低通 ----
    if (!s_f_init) {
        s_f_vx = od.vx; s_f_vy = od.vy; s_f_wz = od.wz;
        s_f_init = true;
    }
    float alpha = (dt_s > 0.0f) ? (dt_s / (MEAS_TAU_S + dt_s)) : 1.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    s_f_vx += alpha * (od.vx - s_f_vx);
    s_f_vy += alpha * (od.vy - s_f_vy);
    s_f_wz += alpha * (od.wz - s_f_wz);

    // ---- 航向保持 ----
    float wz_ref;
    if (fabsf(s_wz_cmd) < WZ_CMD_EPS) {
        float err = wrap_pi(s_yaw_ref - od.yaw);
        if (fabsf(err) < YAW_DEADBAND) err = 0.0f;
        float p = YAW_KP * err;
        if (dt_s > 0.0f && dt_s < 0.05f) {
            // 饱和时不再往同方向积分（抗饱和）
            if (fabsf(p + s_i_yaw) < YAW_WZ_MAX || p * err < 0.0f) {
                s_i_yaw = clampf(s_i_yaw + YAW_KI * err * dt_s, YAW_I_MAX);
            }
        }
        wz_ref = clampf(p + s_i_yaw, YAW_WZ_MAX);
    } else {
        // 主动转向：基准跟着车头走，松手（wz 指令归零）那一刻航向无跳变；积分清零
        s_yaw_ref = od.yaw;
        s_i_yaw = 0.0f;
        wz_ref = s_wz_cmd;
    }

    // ---- 车体速度 PI 修正 ----
    float ex = s_vx_cmd - s_f_vx;
    float ey = s_vy_cmd - s_f_vy;
    float ew = wz_ref   - s_f_wz;

    float wx = gate_weight(s_vx_cmd, s_f_vx);
    float wy = gate_weight(s_vy_cmd, s_f_vy);
    float ww = gate_weight(wz_ref,   s_f_wz);

    if (dt_s > 0.0f && dt_s < 0.05f) {
        // 积分单独限幅（抗饱和）：积分项最多贡献 CORR_MAX
        // 积分按门控权重渐进积累（w=0 时不积，避免起步滞后被积成冲过头）
        s_i_vx = clampf(s_i_vx + wx * ex * dt_s, CORR_MAX_VXY / VEL_KI_VXY);
        s_i_vy = clampf(s_i_vy + wy * ey * dt_s, CORR_MAX_VXY / VEL_KI_VXY);
        s_i_wz = clampf(s_i_wz + ww * ew * dt_s, CORR_MAX_WZ  / VEL_KI_WZ);
    }

    // 修正量 = 门控权重 × PI 输出：起步段 0，跟上后连续淡入到 1（无开关台阶）
    float cx = wx * clampf(VEL_KP_VXY * ex + VEL_KI_VXY * s_i_vx, CORR_MAX_VXY);
    float cy = wy * clampf(VEL_KP_VXY * ey + VEL_KI_VXY * s_i_vy, CORR_MAX_VXY);
    float cw = ww * clampf(VEL_KP_WZ  * ew + VEL_KI_WZ  * s_i_wz, CORR_MAX_WZ);

    float vx_ref = s_vx_cmd + cx;
    float vy_ref = s_vy_cmd + cy;
    float wz_final = wz_ref + cw;

    // ---- 车体系 → 四轮目标（全向逆解）----
    kinematics_inverse(vx_ref, vy_ref, wz_final, wheel_target);
    for (int i = 0; i < WHEEL_NUM; i++) {
        wheel_target[i] = clampf(wheel_target[i], WHEEL_CMD_MAX);
    }
}