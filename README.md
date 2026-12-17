# ESP32-S3 micro-ROS 麦轮全向底盘

基于 **ESP32-S3 + ESP-IDF + micro-ROS** 的四轮麦克纳姆轮底盘。ESP32-S3 作为一个完整的 ROS 2 节点（`esp32_car`）运行，通过 WiFi + UDP 连接上位机的 micro-ROS Agent，直接接收 `/cmd_vel` 并回报 `/odom`、电池电压与状态位。

- 10 ms（100 Hz）四轮独立速度闭环：增量式 PID + 死区前馈 + 斜率限制
- 麦轮全向运动学：前进 / 后退、左右横移、原地自转
- 上电自检（四轮探针 + 死区标定）、500 ms 指令超时保护、堵转锁存、低压迟滞报警
- 100 ms 里程计积分发布，10 Hz 实测 10.02 Hz

> 本项目来自嵌入式课程实践，包含从外设练习到 micro-ROS 底盘联调的完整代码；主工程为 `firmware/ros_04_car_base`。

---

## 功能概览

| 模块 | 说明 |
| --- | --- |
| 速度闭环 | 4 路独立增量式 PID（`KP 1.2 / KI 0.3 / KD 0.15`），前馈 = `0.85 × 死区`（实测死区 240），PID 微调限幅 `±120` |
| 起步平滑 | 目标速度斜率限制 `1.5 m/s²`，避免四轮静摩擦不一致导致的起步偏航 |
| 运动学 | X 型麦轮布局；逆解 / 正解按轮使用 `TURN_LEVER_*`，补偿中轴到左/右轮 3 mm 的装配偏差 |
| 编码器 | PCNT 正交解码 ×4 倍频，1040 脉冲/圈，轮半径 0.030 m |
| 电机驱动 | MCPWM 约 25 kHz，占空比 0–300（75% 限幅），H 桥正反转 / 刹车 / 滑行 |
| 保护 | 500 ms 无 `/cmd_vel` 自动停；占空比顶限幅 + 误差反向持续 1 s 判断堵转并**锁存**，需 `/fault_clear` 解除 |
| 电池监控 | ADC 8 次平均（系数 4.03）；5.8 V 报警 / 6.1 V 解除，1 Hz 连续 3 次去抖；只报警不干预运动 |
| ROS 接口 | 3 订阅 + 3 发布（受预编译库 `MAX_PUBLISHERS = 3` 限制，低压与故障合并为 `/status` 位掩码） |

## 硬件与接线

- 主控：ESP32-S3 开发板（YB-EET01-V2.0 扩展板，板载 4 路电机 / 编码器接口）
- 电机：4 路直流减速电机 + 正交编码器；电池 7.4 V 2S 锂电池
- 蜂鸣器：GPIO46；LED：GPIO45；电池采样：GPIO3（ADC1_CH2，10K/3.3K 分压，系数 4.03）

| 板载接口 | 车轮 | 电机 A/B | 编码器 A/B |
| --- | --- | --- | --- |
| Motor1 | 左前 FL | GPIO4 / 5 | GPIO6 / 7 |
| Motor2 | 左后 RL | GPIO15 / 16 | GPIO47 / 48 |
| Motor3 | 右前 FR | GPIO9 / 10 | GPIO11 / 12 |
| Motor4 | 右后 RR | GPIO13 / 14 | GPIO1 / 2 |

**麦轮安装方向（俯视，车头朝上）必须是 X 型：**

```text
FL  \        /  FR
       [车体]
RL  /        \  RR
```

> 同侧两个轮子的辊子同向（`\ \` 与 `/ /`）是错误的，会导致"横移变成旋转、自转画圈"。
> 修正方法：对调左后 / 右后两个轮子即可，无需改代码（对调前轮会变成 O 型，自转没有驱动力）。

## 目录结构

```text
firmware/
├── ros_04_car_base/        ★ 主工程：micro-ROS 麦轮底盘
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults  WiFi / Agent 配置模板（需自己填写）
│   └── main/
│       ├── main.c          装配 + 上电自检 + ROS 接口层（订阅 / 发布）
│       ├── car_config.h    唯一常量源：几何、极性、周期、阈值
│       ├── kinematics.c/.h 麦轮正 / 逆运动学（纯几何）
│       ├── speed_loop.c/.h 10 ms 速度环：PID + 前馈 + 保护锁存
│       ├── motor_hal.c/.h  MCPWM 电机驱动
│       ├── encoder_hal.c/.h PCNT 编码器读取
│       ├── battery_mon.c/.h ADC 电池电压
│       ├── battery_guard.c/.h 低压迟滞报警状态机
│       └── buzzer_hal.c/.h 蜂鸣器
├── ros_01_wifitest/        WiFi STA 连通性验证
├── ros_02_publisher/       micro-ROS 发布测试（/publisher Int32 10 Hz）
├── ros_03_subscriber/      micro-ROS 订阅测试（/subscriber Int32）
└── led_test/               远程点灯（/led_cmd → GPIO45）
tools/
├── vm_teleop_keys.py       键盘遥控节点（w/a/s/d/q/e / 空格 / j / f / r / , .）
├── ground_matrix.py        落地验收矩阵（S0~S6 自动发 cmd_vel）
├── vm_serial_cap.py        抓串口遥测日志
└── parse_odom.py           从串口日志 / odom 中解析轮速
```

## 系统架构

```text
Ubuntu 22.04（ROS 2 Humble）                     ESP32-S3（节点 esp32_car）
┌───────────────────────────────┐   UDP 8090    ┌────────────────────────────────────┐
│ micro_ros_agent               │◀─────────────▶│ micro_ros_task（24 KB 栈）           │
│  /opt/ros/humble  ros2 CLI    │   XRCE-DDS    │   订阅 /cmd_vel /coast /fault_clear │
│  tools/vm_teleop_keys.py      │               │   定时发布 /odom 10 Hz              │
└───────────────────────────────┘               │            /battery_voltage /status │
                                                │ speed_task（core1，10 ms，100 Hz）  │
                                                │   PCNT → 轮速 → PID + 前馈 → MCPWM  │
                                                │ battery_guard（1 Hz 状态机）        │
                                                └────────────────────────────────────┘
```

**分层约定（单向依赖）：**

1. **HAL 层**（`motor_hal` / `encoder_hal` / `battery_mon` / `buzzer_hal`）：只碰硬件，不做控制决策。
2. **控制层**（`speed_loop`）：唯一允许写占空比的层；速度环任务独占写，外部只通过 `set_target/stop/get/clear_fault` 调用。
3. **几何层**（`kinematics`）：无状态纯函数，只做车体速度与四轮速度互换，不包含极性。
4. **接口层**（`main.c`）：装配、自检、ROS 回调；回调内不直接写电机。

### 上电流程

1. 初始化电机、编码器、ADC → 四轮依次给 `{160, 200, 220, 240}` 占空比各 250 ms，回读编码器计数（探针自检，阈值 ≥ 30 脉冲）。
2. 死区标定 → 初始化闭环 → 自检失败则停机（`while (1)`）。
3. 自检通过后才武装 `battery_guard`（避免电池未接通时被 USB 回灌电压误触发）。
4. 连接 WiFi → 连接 Agent → 初始化节点 `esp32_car` → 创建 3 订阅 + 3 发布器 + 100 ms 定时器 → executor 循环。

## ROS 2 接口

| 话题 | 方向 | 类型 | 频率 | 说明 |
| --- | --- | --- | --- | --- |
| `/cmd_vel` | 订阅 | `geometry_msgs/Twist` | 事件 | `linear.x` 前进；`linear.y` 左移；`angular.z` 逆时针自转 |
| `/coast` | 订阅 | `std_msgs/Bool` | 事件 | `true`=滑行（自由滚），`false`=刹车（默认） |
| `/fault_clear` | 订阅 | `std_msgs/Bool` | 事件 | `true`=清除堵转保护锁存 |
| `/odom` | 发布 | `nav_msgs/Odometry` | 10 Hz | `odom` → `base_link`，`x/y/yaw` 积分 + 四轮速度 |
| `/battery_voltage` | 发布 | `std_msgs/Float32` | 1 Hz | 电池电压 |
| `/status` | 发布 | `std_msgs/Int32` | 1 Hz | 位掩码：bit0 = 低压报警 WARN，bit1 = 保护锁存 fault |

限幅：`VXY_LIMIT_MPS = 0.60`，`WZ_LIMIT_RPS = 2.00`；超时 `CMD_VEL_TIMEOUT_MS = 500`。

## 关键参数速查（`main/car_config.h` 及 `speed_loop.c`）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| 轮半径 / 轴距 / 轮距 | 0.030 m / 0.145 m / 0.156 m | 实测几何尺寸 |
| 半轮距（左 / 右） | 0.0795 m / 0.0765 m | 3 mm 装配偏差补偿 |
| 编码器 | 1040 脉冲/圈 | 13 线 × 4 倍频 × 20 减速比 |
| PID | KP 1.2 / KI 0.3 / KD 0.15 | 增量式，10 ms 周期 |
| 前馈 / 死区 | 0.85 × 死区（实标 240） | 占空比满量程按 400 计，限幅 300 |
| `TRIM_MAX` | 120 | PID 修正硬上限（曾误设 300 → 极限环抖动） |
| `SLEW_MPS2` | 1.5 m/s² | 目标斜率限制 |
| 低压阈值 | WARN 5.8 V / CLEAR 6.1 V | 迟滞 + 1 Hz × 3 次去抖 |
| 电机符号 | `{-1, -1, +1, +1}` | FL、RL、FR、RR，接线/齿轮箱镜像修正 |

## 快速开始

### 1. 准备环境

- Ubuntu 22.04（虚拟机或实体机）
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)
- [ESP-IDF v5.3.5](https://docs.espressif.com/projects/esp-idf/en/v5.3.5/)
- micro-ROS：`micro_ros_espidf_component`（humble 分支）与 `micro_ros_agent`

```bash
# micro-ROS 组件（按原工程约定放到 ~/esp32_ros/ 下）
mkdir -p ~/esp32_ros && cd ~/esp32_ros
git clone -b humble https://github.com/micro-ROS/micro_ros_espidf_component.git
```

> 组件需要先在 `colcon.meta` 中设置 `RMW_UXRCE_MAX_PUBLISHERS=3`、`MAX_SUBSCRIPTIONS=3`、`MAX_HISTORY=3` 并编译出 `libmicroros.a`（本工程按预编译库 12 MB 使用）。
> 如果组件不在 `~/esp32_ros/micro_ros_espidf_component`，请修改各工程根目录 `CMakeLists.txt` 中的 `EXTRA_COMPONENT_DIRS`。

### 2. 配置 WiFi 与 Agent 地址

编辑 `firmware/ros_04_car_base/sdkconfig.defaults`（或直接 `idf.py menuconfig`）：

```ini
CONFIG_ESP_WIFI_SSID="你的WiFi名称"
CONFIG_ESP_WIFI_PASSWORD="你的WiFi密码"
CONFIG_MICRO_ROS_AGENT_IP="运行Agent的电脑IP"
CONFIG_MICRO_ROS_AGENT_PORT="8090"
```

### 3. 编译烧录

```bash
source ~/esp-idf/export.sh
cd firmware/ros_04_car_base
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

上电（车轮需悬空）后串口会依次打印四轮探针计数、死区标定结果和 `底盘就绪`，随后连接 Agent。

### 4. 启动 Agent 与遥控

```bash
# 终端 1：Agent
source /opt/ros/humble/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8090

# 终端 2：键盘遥控
source /opt/ros/humble/setup.bash
python3 tools/vm_teleop_keys.py
```

### 键盘键位（`tools/vm_teleop_keys.py`）

| 键 | 动作 |
| --- | --- |
| `w` / `s` | 前进 / 后退（vx） |
| `a` / `d` | 左横移 / 右横移（vy） |
| `q` / `e` | 左自转 / 右自转（wz） |
| `空格` | 零速（按当前模式刹车或滑行） |
| `j` | 切换 滑行 / 刹车 模式（发布 `/coast`） |
| `f` | 速度档循环 0.2 → 0.4 → 0.6 m/s |
| `r` | 清除保护锁存（发布 `/fault_clear`） |
| `,` / `.` | 角速度档减小 / 增大（0.2–2.0 rad/s） |
| `Ctrl-C` | 退出（退出前发零速） |

## 验收数据

| 项目 | 结果 |
| --- | --- |
| `/odom` 频率 | 10.02 Hz（加电池守护后 9.95 Hz） |
| 稳态轮速（0.6 档） | 0.58–0.63 m/s（±4%，接近 1 脉冲量化底） |
| 换轮修正后 S1 直线 | `vx ≈ 0.26`，`/status = 0` |
| 换轮修正后 S3 横移 | `vy ≈ 0.26`，`/status = 0` |
| 换轮修正后 S5 自转 | `wz ≈ 0.51`，`/status = 0` |
| 低压测试 | 拔电池 43.9 s 进入 WARN；插回 56.9 s 解除 |

## 调试与踩坑记录

- **第 4 个发布器会让整个 ROS 任务 abort**：预编译 `libmicroros.a` 写死 `MAX_PUBLISHERS = 3`，所以低压与故障合并为 `/status` 位掩码（bit0 / bit1）。
- **自转画圈（花朵轨迹）**：`TRIM_MAX` 误设为 300 → PID 在前馈上满幅摆动（bang-bang 极限环）；改回 120 后恢复。
- **起步偏航**：四轮静摩擦不一致；加目标斜率 `1.5 m/s²` 后起步同步。
- **横移变成旋转**：机械上辊子"同侧同向"（非 X 非 O）；约束方程会解出 `wz ≈ vy / a`，对调左后 / 右后轮成 X 型即修复，代码零改动。
- **横移 12 Hz 抖动**：麦轮辊子多边形效应 + 衬套粘滑；可检查辊子顺滑度 / 顶丝旷量，软件可加 `VY_LIMIT` 降速。
- **ADC 读的是板内电源轨**：电池未接通时 USB 回灌约 4.9 V，会被误判低压；因此只有自检通过后才武装报警。

## 说明

- `firmware/ros_01_wifitest` 为早期 WiFi 连通性验证（不依赖 micro-ROS）；`ros_02/03`、`led_test` 为 micro-ROS 链路分步验收例程。
- 所有代码仅用于学习与实验；接线和调试请确保车轮悬空、电池规格匹配。

## License

[MIT](LICENSE)