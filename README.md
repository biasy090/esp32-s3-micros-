# ESP32-S3 四轮全向底盘 · ROS 2 上层服务与控制系统

一套从 **ESP32-S3 10ms 实时控制环 + micro-ROS** 到 **Linux C++17 / ROS 2 Humble 上层服务** 的完整四轮全向底盘项目：包含固件、安全网关、六段自动验收 Action、SQLite 黑匣子、单页 Web 控制台和命令行工具，能够实车完成从运动控制到数据记录、远程操作和故障复盘的闭环。

## 项目亮点

- **端到端完整链路**：ESP32-S3 固件 → micro-ROS → Linux 网关 / 任务引擎 / 黑匣子 / Web 服务 / CLI → 浏览器控制台，不是单模块 demo。
- **安全兜底可验证**：`/cmd_vel` 只有 `car_gateway` 一个发布者，令牌租约 + odom 看门狗 + 固件 10ms 独立看门狗三层防护。实测原地 0.3 rad/s 时 `kill -9 car_gateway`，odom 角速度 0.373s 归零；杀 `micro_ros_agent` 时由固件看门狗先刹车，比原 ROS 任务超时早约 1s。
- **六段自动验收**：ROS 2 Action 实现前移 / 左移 / 右移 / 后退回原点 / 左自转 360° / 右自转 360° 六段序列；三轮实车验收全部成功，平移均值 0.54–0.57 m（目标 0.50 m），左右转均值 361.4° / 361.8°。
- **工程化与可观测性**：SQLite WAL 黑匣子（独立写线程、`odom_stale` 连续 2 次确认、退出 `SQLITE_CHECKPOINT_TRUNCATE`）、只读查询连接、10 Hz WebSocket（最新帧槽位 + 每连接读超时，慢客户端不阻塞）；68 项单元测试全部通过。

## 目录结构

```
.
├── firmware/ros_04_car_base/   # ESP32-S3 / ESP-IDF 5.3 / FreeRTOS / micro-ROS 固件
├── car_host/                  # Linux C++17 / ROS 2 Humble 上层服务包
├── docs/car_host_design.md    # 系统设计、接口约定与验收记录
├── tools/                     # 标定、运动测试、遥测与串口辅助脚本
├── LICENSE
└── README.md
```

`car_host/` 是一个独立 ROS 2 包，目录内另有完整说明（`car_host/README.md`）：

- `car_gateway`：唯一 `/cmd_vel` 发布者、20 Hz 令牌仲裁、odom 看门狗、fault 锁存
- `car_mission`：`/run_mission` Action 六段验收引擎
- `car_recorder`：遥测环形缓冲、SQLite WAL 落库、黑匣子
- `car_web`：REST + WebSocket + 单页控制台
- `carctl`：`bench / report / incidents` 与 `carctl web status/run/cancel/stop/report`

## 系统分层

```
ESP32-S3 (FreeRTOS, 10ms speed_task)
  ├─ 增量式 PID + 死区前馈速度环、正交编码器、IMU 航向
  ├─ 指令看门狗：>300ms 未收到 cmd_vel 本地刹车
  └─ micro-ROS over WiFi
          │ /odom /status /battery_voltage /cmd_vel
          ▼
Linux / ROS 2 Humble
  ├─ car_gateway：唯一 /cmd_vel 发布者，令牌租约 + odom/fault 保护
  ├─ car_mission：ROS 2 Action 六段任务，取消时先 revoke 再置终态
  ├─ car_recorder：SQLite WAL 黑匣子 + 统计
  └─ car_web / carctl web：REST、WebSocket、远程 CLI
```

## 快速开始

### 1. 固件（ESP32-S3）

依赖 ESP-IDF 5.3.x 与 micro-ROS ESP-IDF component（按原工程放在 `~/esp32_ros/micro_ros_espidf_component`，并按你的环境调整 `main/idf_component.yml` 或组件路径）。

```bash
cd firmware/ros_04_car_base
cp sdkconfig.defaults sdkconfig
# 编辑 sdkconfig：填入 WiFi SSID / 密码与 micro-ROS Agent IP（不要提交 sdkconfig）
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

`sdkconfig.defaults` 中是可提交的占位配置，真实 WiFi 与 Agent 地址只在本地 `sdkconfig` 中填写。

### 2. 上层服务（Ubuntu 22.04 + ROS 2 Humble）

```bash
mkdir -p ~/esp32_ros/car_host_ws/src
cp -r car_host ~/esp32_ros/car_host_ws/src/
cd ~/esp32_ros/car_host_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select car_host
source install/setup.bash
```

前提：真车 ESP32 已上电，`micro_ros_agent` 已在目标 ROS 域（默认 `ROS_DOMAIN_ID=0`）运行；启动前确认没有旧网关占用 `/cmd_vel`。

```bash
# 默认：db=~/esp32_ros/data/car.db，bind=127.0.0.1:8080，turn_lead_s=0.18
ros2 launch car_host real_m3.launch.py
```

浏览器打开 `http://127.0.0.1:8080`；默认只监听本机，页面无鉴权，局域网访问需显式传 `bind_host:=0.0.0.0` 并自行评估风险。

### 3. 远程 CLI

```bash
ros2 run car_host carctl web status
ros2 run car_host carctl web run --repeats 1 --dist 0.2 --scale 1.0 --follow
ros2 run car_host carctl web cancel
ros2 run car_host carctl web stop
ros2 run car_host carctl web report --last 20 --csv /tmp/stats.csv
```

`/api/stop` 只报告取消/revoke 调用结果与终态是否确认，不声称车辆已物理停止；物理停止由网关租约（0.3 s）+ 固件 300 ms 看门狗兜底。

## 接口与行为约定

- REST：`/api/status`、`/api/link`、`/api/runs`、`/api/stats`、`/api/incidents`、`/api/mission`、`/api/mission/cancel`、`/api/cmd`、`/api/stop`
- WebSocket：`/ws/live`，10 Hz 推送最新帧，默认最多 4 个并发连接
- 输入校验：`repeats` 1..20、`dist_m` 0.05..2.0、`scale` 0.2..2.0、`vx/vy` ±0.6、`wz` ±2.0、`lease_ms` 100..1000；非法 JSON/字段返回 400 + 字段名；请求体 >16KB 由 HTTP 层返回 413 空 body
- 低电（`/status` bit0）仅遥测上报、不拦截运动，板载蜂鸣器提示；`fault`（bit1）才锁存零速
- `odom` 断流 >500ms 页面显示 `robot_link=false`，但网页 ↔ `car_web` 链路仍可在线

## 测试

```bash
source /opt/ros/humble/setup.bash
cd ~/esp32_ros/car_host_ws
source install/setup.bash
colcon test --packages-select car_host --event-handlers console_direct+
colcon test-result --verbose
```

当前回归：**11 个测试可执行 / 57 个 gtest 用例；`colcon test-result` 68 tests, 0 errors, 0 failures, 0 skipped**。

## 已知限制

- 右后轮存在批次差异带来的轴向旷量与轻微内倾，S1/S4 的离散数据目前只作基线，需机械修复后再做最终精度复验。
- 真车 + `real_m3.launch.py` 的无混源网页复验待做；此前混源测试数据只证链路，不作精度依据。
- Web 页面无鉴权，默认仅监听 `127.0.0.1`，适合本机或受信局域网演示。

更详细的设计、评审结论和验收记录见 [`docs/car_host_design.md`](docs/car_host_design.md) 与 [`car_host/README.md`](car_host/README.md)。

## License

MIT