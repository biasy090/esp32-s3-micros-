# car_host（M0 → M3）

Linux 上层服务（C++17 / ROS 2 Humble）：网关仲裁 + 六段验收 Action + SQLite 黑匣子 + `car_web` 单页面板 + `carctl web` 远端子命令。

## 当前完成内容

### M0：骨架 / 纯逻辑 / 网关

- `RingBuffer<T, N>`：SPSC 无锁环形缓冲（`include/car_host/ring_buffer.hpp`）+ gtest（含多线程回绕测试）
- `mission_math`：odom 增量投影、阶段终止判定（含转向提前量 `dyaw + max(0,wz)*lead`）+ gtest
- `safety_core`：网关令牌仲裁 / odom 看门狗 / fault 锁存 / 租约过期 / 限幅 + gtest
- `car_gateway`：唯一 `/cmd_vel` 发布者（20Hz），订阅 `/odom /status /battery_voltage`，
  提供 `~/submit_cmd`（SubmitCmd 服务）与 `~/revoke`（Trigger 服务）
- 安全语义：`/status` bit1=`fault` 会锁存零速并中止任务；bit0=低电只作为遥测状态上报，
  不拦截手动/任务运动（板载蜂鸣器负责低压提示）。odom 超时、令牌过期或越界指令同样走零速保护。

### M0.5：固件安全补丁（已编译并烧录）

- 固件 `main/speed_loop.{c,h}` 新增 `speed_loop_kick()` + 10ms 实时任务 `speed_task` 内的指令看门狗：
  - `cmd_vel_callback` 每次收到 `/cmd_vel` 先喂狗（记录毫秒时间戳）
  - `speed_task`（core1，10ms 周期）检查 `s_enabled && 超过 300ms 未喂狗` → `speed_loop_stop(true)` 本地刹车
  - 不依赖 micro-ROS 任务 / WiFi / agent / Linux 网关存活；即使 `car_gateway` 被 `kill -9` 或 agent 被杀，也由固件刹车
- `main/main.c` 的 `CMD_VEL_TIMEOUT_MS` 500 → 300，与本地看门狗阈值一致（原 ROS 任务超时保留为第二道）
- **状态（2026-12-24，满电 7.08V 真机动态验证通过）**：
  - `idf.py build` 通过，`idf.py -p /dev/ttyUSB0 flash` 烧录成功，串口启动日志正常（自检四轮探针均转起、IMU 标定完成）
  - **Test A（车原地 0.3 rad/s 转，`kill -9 car_gateway`，agent 仍在线）**：
    - `/odom` 角速度在 kill 后 **0.373s** 降到 0（0.42 → -0.00 rad/s）
    - 串口同时打出 `W SPEED_LOOP: 指令看门狗：超过 300 ms 未收到 cmd_vel，本地刹车` 与 `CAR_ROS: cmd_vel 超时 300ms，刹车`
  - **Test B（车转，`kill -9 micro_ros_agent`，网关仍继续发 /cmd_vel）**：
    - 串口先打 `SPEED_LOOP: 指令看门狗…本地刹车`（ESP 43076 ms）
    - 原 ROS 任务里的 `cmd_vel 超时 300ms，刹车` 直到 **ESP 44056 ms（晚约 1.0s）** 才出现（agent 死后 micro-ROS 任务卡住）
    - 说明此时真正先把车刹住的是 `speed_task` 里的独立看门狗，而不是原来的 ROS 定时器
  - 复现脚本：`~/esp32_ros/m05_test.py`（重启 agent → 串口复位 → 等自检/连接 → 两轮测试 → 清理并复位恢复连接）
- 说明：串口日志的 host 时间戳受 USB-UART/WiFi 缓存影响，精确阈值以固件内 `CMD_WATCHDOG_MS=300`（从“最后一次收到 cmd_vel”起算）和 `/odom` 停机时间为准。

### M1：`car_mission` Action 引擎（S1~S6）

- 接口：`action/RunMission.action`
  - goal：`int32 repeats`（≤0→1，上限 20）、`float64 dist_m`（≤0→0.50）、`float64 scale`（≤0→1.0）
  - feedback：`run_idx / repeats / stage_no / stage_name / progress / fwd / lat / dyaw_deg / elapsed_s`
  - result：`bool success / string summary`（summary 是逐段表格 + 最终位姿）
- 六段“回到原点”验收序列（平移首尾相接回到起点、左右自转互相抵消，便于每轮后人工复位再确认下一轮）：
  - S1 前移 0.50m（vx=+0.20）
  - S2 左横移 0.50m（vy=+0.20）
  - S3 右横移 0.50m（vy=-0.20）
  - S4 后退 0.50m（vx=-0.20，返回原点）
  - S5 原地左转 360°（wz=+0.80）
  - S6 原地右转 360°（wz=-0.80）
  - `settle_s=0.60`：到点立刻收回令牌 → 网关下一拍零速 → 停稳窗口继续积分，
    上报的实测值包含减速尾（与 Python 脚本口径一致）
  - `turn_lead_s` 默认 0.18s（实车经验值），左转和右转都按各自旋转方向的实测角速度加提前量
- 架构与 Action 三条硬规则：
  1. `handle_accepted` **只入队 + notify**，绝不同步执行；独立 worker 线程顺序执行队列里的目标
  2. 所有退出路径（成功/超时/阶段 cmd 被拒/fault/异常/取消）统一由一个 `finishGoal()` 出口
     且只调用一次 `succeed() / abort() / canceled()`
  3. 取消：`cancel_callback` 接受后，worker 在 ≤1 拍（≤50ms）发现 `is_canceling()`，
     先 `revoke` 收回令牌让车停，再置 `canceled` 终态；进程挂掉还有网关租约（0.3s）→ 固件看门狗（0.3s）兜底
- 安全链路：mission **不直接发 `/cmd_vel`**，只以 20Hz 调 `/car_gateway/submit_cmd`（`source="mission"`,
  `lease_s=0.30`）；阶段结束/取消调用 `/car_gateway/revoke`；仅在 mission 自己确实拿到令牌时才 revoke，
  不会误抢 manual 的控制权
- 原点对齐：任务开始时先轻推 `vx=0.02*scale` 约 0.12s（≈2.4mm）触发固件“首条非零 cmd_vel 清零原点”，
  收令牌停稳 0.25s 后再进入 S1；`prime_origin:=false` 可关闭
- 故障/断链：`/status bit1=1` 任意时刻 → abort；odom 超过 `odom_timeout_s=0.5s` 未更新 → abort；
  单段超时 → abort；被别的来源占令牌导致 `submit_cmd` 被拒 → abort（不抢权）

### M2：`car_recorder` + `carctl`（SQLite WAL / 黑匣子 / 统计）

- 数据流：`/odom /status /battery_voltage /cmd_vel` → recorder 订阅（只读，不参与控制）；
  `car_mission` 在终态前经 `/car_recorder/record_run` 提交整轮结果（`RecordRun.srv` + `StageResult.msg`），
  recorder 写线程事务提交后才返回 `ok=true`
- 写线程：ROS 回调只拷贝/入队（有界队列），唯一写线程独占 SQLite 连接，每 `batch_ms=100ms` 批量事务；
  `record_run` 只在 worker 线程同步等最多 300ms，recorder 不在/超时只告警，不影响 mission 终态
- SQLite 配置：`WAL` + `synchronous=NORMAL` + `wal_autocheckpoint=0` + `busy_timeout=5000` +
  `foreign_keys=ON` + `temp_store=MEMORY` + `cache_size=-8000`；数据库路径启动时检查，
  拒绝 NFS/SMB/CIFS/FUSE，只允许本地文件系统（默认 `~/esp32_ros/data/car.db`）
- 索引只建两个：`idx_runs_started_at(runs.started_at_ms)`、`idx_events_ts(events.ts_ms)`；
  `stages` 联合主键 `(run_id, run_idx, stage_no)` 覆盖按 run 关联查询
- checkpoint：运行中写线程空闲且 WAL ≥ 8MB 时 `PASSIVE`；正常退出时写队列清空后 `TRUNCATE` 收尾
- 黑匣子：内存保留最近 30s@10Hz 的 `TelemetrySample`（300 条）；触发条件：
  - `/status bit1` 上升沿 → `fault`
  - `/odom` 超过 300ms 未更新且连续 `stale_confirm_count=2` 次检查（约 500ms）才触发 `odom_stale`，
    触发后锁存，odom 恢复稳定 1s 后才重新布防
  - mission 终态 `aborted`/`canceled` → 写入 `mission_aborted`/`mission_canceled` 黑匣子
  - 成功轮只写 `runs/stages`，不写 `incidents`；`incidents` 只记录故障、取消、中止和 odom 断流事件
  触发后把快照写入 `incidents` + `samples`，并记录 `events`
- 表：`runs / stages / events / incidents / samples`
- `carctl`：
  - `carctl bench --runs N --dist 0.5 --scale 1.0 [--pause 1.0] [--no-confirm]`：C++ Action 客户端每轮发一次 goal；
  默认在每轮结束后停车等待，提示将小车复位到起点并输入 `y` 确认后才发下一轮（输入 `q`、其他内容或 stdin 结束则安全停止）；
  `--no-confirm` 才恢复自动连续跑（按 `--pause` 停留）
  - `carctl report --last N [--db PATH] [--csv FILE]`：按阶段输出样本数/均值/σ/最大绝对误差/平均用时
  - `carctl incidents --last N [--db PATH]`：列出故障黑匣子事件

### M3：`car_web` 单页面板（REST + WebSocket + 只读 SQLite）

- 交付：`car_web` 节点、单文件页面 `web/index.html`、`real_m3.launch.py`、3 组新单测；`third_party/httplib.h`（cpp-httplib 0.72.0，header-only，含 WebSocket）和 `third_party/nlohmann/json.hpp`（v3.11.3）已随包放置并附许可证
- 分层（`include/car_host/`、`src/`）：
  - `web_state.hpp`：纯逻辑层，**不引用 httplib / sqlite3**；请求结构、参数范围校验、查询参数解析、统一错误字段，可独立单测
  - `telemetry_cache.hpp`：缓存 `/odom /status /battery_voltage`；锁内只拷贝快照，锁外计算年龄/频率/链路状态与 JSON
  - `live_frame.hpp`：最新帧槽位，只保存“已序列化 JSON 的 `shared_ptr`”，读者取最新一份
  - `mission_bridge.hpp/.cpp`：`MissionBridge` 显式状态机（`idle / starting / running / cancel_requested / terminated / cancel_unconfirmed`）+ Action 客户端；`GatewayBridge` 封装 `/car_gateway/submit_cmd` 与 `/car_gateway/revoke`
  - `web_db.hpp/.cpp`：只读 SQLite 查询层（runs / stages / 统计 / incidents）
  - `car_web_node.cpp`：HTTP 服务、REST 路由、WebSocket 路由、遥测订阅、10 Hz 最新帧定时器
- REST 接口（默认 `127.0.0.1:8080`）：

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/` | 单文件控制台页面（无 CDN，断网可开） |
| GET | `/api/status` | 机器人链路、遥测、任务状态/进度、WebSocket 连接数、数据库路径（与 WS 帧同结构） |
| GET | `/api/link` | 链路诊断：`robot_link / odom_timeout_ms / odom_age_ms / telemetry` |
| GET | `/api/runs?last=N`、`/api/runs/{id}` | 历史轮次列表 / 单轮详情 + 六段明细（`last` 1..100，默认 20） |
| GET | `/api/stats?last=N` | 最近 N 轮中 `succeeded` 轮次的阶段统计（均值/σ/最大误差等） |
| GET | `/api/incidents?last=N` | 黑匣子事件列表 |
| POST | `/api/mission` | 发任务 `{repeats, dist_m, scale}`，校验通过返回 `202`；已有任务/取消未确认返回 `409 mission_conflict` |
| POST | `/api/mission/cancel` | 发取消请求；受理返回 `202`，等待服务端终态（不声称已停） |
| POST | `/api/cmd` | 手动速度 `{vx, vy, wz, lease_ms}`，转 `/car_gateway/submit_cmd`（`source=manual`） |
| POST | `/api/stop` | 急停：取消任务 + 调 `/car_gateway/revoke`；返回 `stop_requested / cancel_requested / revoke_ok / terminal_confirmed / mission_state`，**不返回“物理已停”** |
| WS | `/ws/live` | 10 Hz 推最新帧；连接数上限默认 4，超限先发错误 JSON 再关闭 |

- WebSocket 并发模型：**没有“广播线程遍历连接逐个 send”**。10 Hz 定时器只调用 `publishLiveFrame()` 把已序列化 JSON 写入 `LiveFrameSlot`；每条 WS 连接占一个 httplib handler 线程，循环用 50 ms 读超时醒来，检查槽位 `seq` 是否更新后再 `send`；慢客户端只阻塞自己的连接，不影响定时器和其他连接。`send` / 读超时与服务端 10 s ping、最多 2 次 missed pong 均已配置；线程池默认 24，并保证不低于 `max_ws_clients + 6`。
- 取消与急停语义：`cancel_goal_async` 成功只代表“取消请求已受理”；`MissionBridge` 继续等 `get_result_async()` 的终态回调，超时 5 s 进入 `cancel_unconfirmed` 并拒绝启动新任务；`/api/stop` 只报告 revoke 调用结果与终态是否已确认。物理停止的最终兜底是网关租约（0.3 s）+ 固件 300 ms 看门狗。
- SQLite 只读：每次查询新建 `SQLITE_OPEN_READONLY` 连接，设置 `query_only=ON`、`busy_timeout=2000ms`、`temp_store=MEMORY`、`cache_size=-2000`，查完即关；recorder 侧沿用 WAL。查询失败返回明确 JSON 错误，不崩溃。
- 输入校验与请求体限制：`web_state.hpp` 统一校验（`repeats` 1..20 整数、`dist_m` 0.05..2.0、`scale` 0.2..2.0；`vx/vy` ±0.6、`wz` ±2.0、`lease_ms` 100..1000；`last` 1..100）。
  - 请求体 **≤16KB** 且 JSON/字段非法：返回 `400`，body 为 `{error, message, field?}`；
  - 请求体 **>16KB**：由 cpp-httplib 的 `set_payload_max_length(16KB)` 在进入处理函数前直接拒绝，返回 **HTTP 413、空 body**（不是 400 JSON）。
- 遥测语义：odom 超过 500ms 未更新时 `robot_link=false`，但网页↔car_web 链路仍可在线；低电只作为遥测状态上报，不拦截手动/任务运动。
- 前端：双链路状态分开显示 `页面↔car_web` 与 `car_web↔机器人`；WebSocket 断线按 0.5s→1s→2s→5s 指数退避重连，断开期间每 1 s 降级轮询 `/api/status`；含六段任务控制/进度、按住式手动控制、急停、Canvas 轨迹、统计/轮次/黑匣子面板。
- 暴露面：默认只监听 `127.0.0.1`（仅本机）；**页面无鉴权**，局域网演示需显式传 `bind_host:=0.0.0.0`，同网段任何人都能点急停/发任务，仅建议在可信局域网临时使用。
- `carctl web` HTTP 远端子命令：复用 `car_web` 的 REST 接口，支持 `status / run / cancel / stop / report`；实现见 `src/carctl_web.cpp` + `include/car_host/carctl_web.hpp`，纯格式化/URL 解析逻辑有 `test_carctl_web` 单测。`carctl` 原有 `bench / report / incidents` 不变。

## 构建与测试（Ubuntu 22.04 + ROS 2 Humble）

```bash
source /opt/ros/humble/setup.bash
cd ~/esp32_ros/car_host_ws
colcon build --symlink-install --packages-select car_host
source install/setup.bash
colcon test --packages-select car_host --event-handlers console_direct+
colcon test-result --verbose
```

## 运行（真车）

前提：真车 ESP32 已上电，`micro_ros_agent` 已在目标 ROS 域（默认 `ROS_DOMAIN_ID=0`）运行；确认没有旧网关/旧 launch 残留进程占用 `/cmd_vel`。

```bash
source /opt/ros/humble/setup.bash
source ~/esp32_ros/car_host_ws/install/setup.bash

# 启动网关 + mission + recorder + car_web 四个节点
# 默认：db=~/esp32_ros/data/car.db、bind=127.0.0.1:8080、max_ws_clients=4、turn_lead_s=0.18
ros2 launch car_host real_m3.launch.py

# 可选：临时库、换端口、显式局域网监听（无鉴权，谨慎）
ros2 launch car_host real_m3.launch.py db_path:=/tmp/car_real_test.db port:=18080 bind_host:=127.0.0.1 turn_lead_s:=0.18
```

- 只启动 `car_gateway`、`car_mission`、`car_recorder`、`car_web` 四个节点；`ROS_DOMAIN_ID` 继承当前 shell（必须与 `micro_ros_agent` 一致）。
- 本机浏览器直接打开 `http://127.0.0.1:8080`；Windows 浏览器可通过 SSH 隧道 `ssh -N -L 8080:127.0.0.1:8080 ubuntu22` 后访问同一地址。
- 页面无鉴权，点任务或手动控制会直接驱动真车；机械问题未修复前建议仅只读查看或架空低速，物理停止仍靠网关租约 + 固件看门狗。

`car_mission` 可调参数（`--ros-args -p name:=value`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `cmd_period_s` | 0.05 | mission → 网关提交指令周期（20Hz） |
| `cmd_lease_s` | 0.30 | 每条指令租约（需 ≥ 2×cmd_period，网关上限 1.0s） |
| `settle_s` | 0.60 | 每段后的停稳积分窗口 |
| `turn_lead_s` | 0.18 | 转向提前量（实车经验值） |
| `odom_timeout_s` | 0.50 | 超时无 odom → abort |
| `feedback_period_s` | 0.10 | 反馈周期 |
| `prime_origin` | true | 是否先轻推触发固件原点重置 |
| `prime_s` / `prime_settle_s` | 0.12 / 0.25 | 原点对齐轻推时长 / 停稳时长 |
| `submit_service` / `revoke_service` | `/car_gateway/submit_cmd` / `/car_gateway/revoke` | 网关服务名 |

`car_web` 常用参数（`--ros-args -p name:=value`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `bind_host` / `port` | `127.0.0.1` / `8080` | 监听地址与端口；默认仅本机 |
| `max_ws_clients` | 4 | WebSocket 连接上限；超限返回错误并关闭 |
| `thread_pool_size` | 24 | HTTP/WS 共用线程池，自动不低于 `max_ws_clients+6` |
| `db_path` | `~/esp32_ros/data/car.db` | 只读查询的 SQLite 路径（与 recorder 写入库一致） |
| `db_busy_timeout_ms` | 2000 | 只读连接 busy 超时 |
| `odom_timeout_ms` / `status_timeout_ms` / `battery_timeout_ms` | 500 / 3000 / 5000 | 链路新鲜度阈值 |
| `goal_response_timeout_s` / `cancel_timeout_s` / `run_timeout_s` | 4.0 / 5.0 / 900.0 | Action 响应/取消终态/整轮兜底超时 |
| `ws_period_ms` / `ws_read_timeout_ms` | 100 / 50 | 最新帧生成周期 / WS handler 读超时 |
| `ws_ping_interval_s` / `ws_max_missed_pongs` | 10 / 2 | ping/pong 死连接检测 |

### `carctl web` HTTP 远端子命令

`carctl` 本身在 ROS 包内，用 `ros2 run car_host carctl ...` 调用（下面简写为 `carctl`）。统一 `--url` 或环境变量 `CAR_WEB_URL` 指定服务地址，默认 `http://127.0.0.1:8080`：

```bash
# 状态、急停、取消
ros2 run car_host carctl web status [--url http://127.0.0.1:8080]
ros2 run car_host carctl web cancel [--url http://127.0.0.1:8080]
ros2 run car_host carctl web stop   [--url http://127.0.0.1:8080]

# 发任务：不加 --follow 只提交并返回；加 --follow 轮询进度直到终态
ros2 run car_host carctl web run --repeats 1 --dist 0.2 --scale 1.0 --follow [--timeout 900]

# 只读统计（GET /api/stats），可导出汇总 CSV
ros2 run car_host carctl web report --last 20 [--csv /tmp/web_stats.csv]
```

- `run --follow`：Ctrl+C 会发 `/api/mission/cancel` 并以退出码 130 结束；任务终态 `success && terminal_confirmed` 返回 0，否则返回 1；等待超时会发取消请求并返回 1。
- `cancel`：无活动任务返回 409、退出码 1；受理后只表示“取消请求已发出”，不代表已停。
- `stop`：打印 `cancel_requested / revoke_ok / terminal_confirmed / mission_state` 和说明，绝不宣称物理已停；HTTP 200 即返回 0。
- `report --csv`：导出的是 `/api/stats` 的阶段汇总（`stage_no,name,unit,count,target_value,mean_actual,stddev,max_abs_error,mean_elapsed_s`），与本地 `carctl report --db` 的逐轮明细 CSV 不同。
- 参数校验复用 `web_state.hpp`：非法参数退出码 2（如 `repeats=99`）；URL 非 `http://` 退出码 2；连接失败退出码 1。

## 验收记录

### 单元测试与脚手架拆除（2026-12-25）

- 开发期 SIL 假车（`fake_car_node`、`fake_m1/m2/m3/smoke.launch.py`、`m3_ws_check.py`、`m3_accept.py`）已完成全部功能验收（隔离域全功能 27/27 通过），随后按计划拆除；当前仓库只保留真车 launch 与业务节点。
- 拆除后重新构建并回归：**11 个测试可执行 / 57 个 gtest 用例；`colcon test-result` 为 68 tests, 0 errors, 0 failures, 0 skipped**（`test_ring_buffer / test_mission_math / test_safety_core / test_mission_plan / test_snapshot_ring / test_stats / test_recorder_db / test_web_state / test_telemetry_cache / test_web_db / test_carctl_web`）。

### M0.5 真机动态验证（2026-12-24，电池 7.08V）

- 测试条件：车原地目标 `wz=+0.30 rad/s`（manual，网关 20Hz 续租）；串口全程记录 `SPEED_LOOP`/`CAR_ROS` 日志
- Test A（杀网关）：杀 `car_gateway` 后 `/odom` 角速度 **0.373s** 归零；串口出现 `指令看门狗：超过 300 ms 未收到 cmd_vel，本地刹车`
- Test B（杀 agent）：杀 `micro_ros_agent` 后串口先在 ESP 43076ms 打本地看门狗刹车；ROS 任务里的 `cmd_vel 超时` 到 44056ms（晚约 1.0s）才出现，证明独立看门狗先兜底
- 测试脚本会重启 agent、串口复位、等自检与 ROS 连接就绪后再测，结束后重启 agent 并复位板子恢复连接

### 六段序列三轮实车验收（2026-12-25）

- 测试条件：地面、每轮人工复位到起点并摆正车头、每轮单独确认后发 `carctl bench --runs 1 --dist 0.5 --scale 1.0`
- 结果：**3 轮全部 `succeeded`，每轮 6 段完整通过**（`run_id=1..3`，写入 `~/esp32_ros/data/car.db`）
- 三轮统计（`carctl report --last 3 --csv six_report.csv`）：

| 阶段 | 目标 | 均值 | σ | 最大绝对误差 | 平均用时 |
|---|---|---|---|---|---|
| S1 前移 | 0.500 m | 0.562 m | 0.034 m | 0.101 m | 3.45s |
| S2 左横移 | 0.500 m | 0.542 m | 0.003 m | 0.044 m | 3.69s |
| S3 右横移 | 0.500 m | 0.544 m | 0.007 m | 0.050 m | 3.67s |
| S4 后退 | 0.500 m | 0.565 m | 0.024 m | 0.088 m | 3.52s |
| S5 原地左转 | 360.0° | 361.4° | 1.3° | 2.7° | 8.99s |
| S6 原地右转 | 360.0° | 361.8° | 1.4° | 3.4° | 8.60s |

- 已知机械问题（2026-12-25 肉眼检查）：左右后轮来自两个批次，从车尾向车头看，**右后轮存在轴向旷量且轻微向内侧倾斜**；可能导致平移横摆、S1/S4 过冲离散及轮速里程计偏差。当前不做软件硬补偿，优先检查右后电机/支架/联轴器紧固、左右后轮互换、卡尺对比两批次尺寸；机械修复前上述精度数据仅作基线，不当作最终精度结论。
- 架空复验（同日）：S1~S4 平移均通过（0.539/0.531/0.530/0.518 m），S5 原地转因车轮离地车身不转在 17.15s 超时中止，验证了安全退出；架空 yaw 会因车身反作用缓慢偏转，不能用于看世界坐标。
- 排障记录：micro-ROS agent 重启后 ESP32 约 45s 建立新会话；VM 位于 NAT 网段无法直接 ping 主机 WiFi 的板子，靠 VMware NAT UDP 8090 转发；USB 串口目前未接入 VM（无 `/dev/ttyUSB0`）。

### M3 功能验收摘要（2026-12-25）

- 自动化接口验收在隔离域完成：静态页 44436 字节、无外部 CDN、内联 JS 经 esprima 解析通过；服务端 WS 推帧 10.00Hz、最大间隔 100ms；4 个并发 WS 正常，第 5 个收到 `too_many_ws_clients` 并断开；慢 WS 客户端不阻塞快客户端。
- 任务与安全：六段任务 `dist=0.2` 约 25s 成功；空闲/重复发任务 409；运行中手动指令 409；取消进入 `canceled` 且速度归零；急停返回 `revoke_ok=true`、`terminal_confirmed=false`，进入终态后归零；`car_mission` 被杀时 5s 后进入 `cancel_unconfirmed` 并拒绝新任务；odom 断流使 `robot_link=false` 且任务 `aborted`，WS 链路仍在线。
- 数据与生命周期：运行中后台持续并发只读 SQLite 查询 3902 次 0 失败；WAL 模式、`integrity_check=ok`、索引存在；SIGINT 优雅退出后无 `-wal/-shm` 残留；读库连接只读打开，不写业务库。
- 参数与请求边界：`repeats=99`、`last=abc` 等非法参数均 400 且带 `field`；>16KB 请求体返回 HTTP 413 空 body；不存在 run 返回 404；低电注入只上报 `low_battery=true`，不拦截运动，fault 注入才锁存零速。
- 页面 UI 已由用户人工在真实浏览器中操作验证（首屏、实时遥测、任务/手动控制、断线重连、输入校验）；自动化验收覆盖 HTTP/WS 接口与静态页字节/JS 语法，未自行做无头浏览器截图。
- 已知的历史验收限制：此前真车网页流程冒烟测试使用的是开发期假车栈且与真车 `micro_ros_agent` 同处默认域，出现真假数据源混发（odom 频率、电压跳变、统计失真），该次数据只证明“页面→REST→Action→网关→固件”链路贯通，**不作精度依据**；真实数据以三轮实车验收为准。

## 尚未完成 / 下一步

- **机械修复与复验（当前优先）**：
  - 右后轮旷量/内倾：先紧固电机座、联轴器和轮轴螺母，左右后轮互换，卡尺对比两个批次轮毂尺寸
  - 修复后再跑 3 轮六段验收，对比 S1/S4 离散、yaw 漂移和轮速 odom 与卷尺实测
- **真车单链路复验**：停掉旧 launch/网关残留（如果之前跑过旧版假车栈，其进程仍可能在域 0 占用 8080 和 `/cmd_vel`），用 `real_m3.launch.py` + 真车 `micro_ros_agent` 做一轮无混源只读/低速验证；确认 odom/status/battery 频率、双链路分离与急停。
- **项目状态**：M0 / M0.5 / M1 / M2 / M3 与 `carctl web` 的主线功能已完成并在真车或隔离域验收；假车调试脚手架已拆除。剩余为机械精度和真车无混源复验，不需要再开发新功能。
- 架构与接口细节见 `~/esp32_ros/car_host_design.md`。