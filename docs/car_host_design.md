# 四轮全向底盘 · Linux 上层服务系统设计方案（C++17 + ROS 2）

> 定位：保留 micro-ROS / ROS 2 作为通信骨架（项目亮点），在 Ubuntu 22.04 上用 C++ 写一个上层服务：
> **任务调度 + 安全网关 + 自动验收 + 遥测记录 + Web 面板**。
> 目标是让这段经历在简历上同时命中：C++17、ROS 2（rclcpp）、Linux 多线程、网络编程（HTTP/WebSocket）、SQLite、gtest/CI。
>
> 版本：v2（吸收架构评审意见：安全分层、Action 三坑、SQLite 配置、固件看门狗下沉、M0 验证边界）

---

## 1. 为什么用 ROS 2 而不是自研 UDP

- 固件已是 micro-ROS over WiFi，话题接口现成：订阅 `/cmd_vel`、`/coast`、`/fault_clear`；发布 `/odom`、`/battery_voltage`、`/status`。
- ROS 2 是 JD 里的显式关键词，也是技术面最好切入的部分（QoS、executor、callback group、action、launch、composition）。
- 不复刻 micro-ROS agent / DDS，固件控制算法与话题接口不动；只补一处安全补丁（把指令看门狗下沉到 10 ms 实时任务，见 3.5）。
- 固件约束（设计时直接内化）：
  - 发布/订阅上限各 3 个，已占满 → 上层只能用现有 6 个话题，**不加新话题**。
  - `/odom` 10 Hz；`/cmd_vel` 需 ≥20 Hz 连续发（固件收不到新命令会刹车）。
  - 上电后第一条非零 `/cmd_vel` 会触发固件把“当前车头”置为 0° 并清零里程计（起点对齐机制）。
  - `/status` bit0 = 低压 WARN（<5.8 V），bit1 = 保护锁存 fault。
  - 现状：`main.c` 已有 `CMD_VEL_TIMEOUT_MS=500` 超时刹车（零速指令也会立即 `speed_loop_stop(brake)`），但该判断写在 micro-ROS 任务的 `odom_timer_callback` 里，**和通信栈同生共死**，不能算独立的安全层 → 见 3.5。

### 1.1 安全分层（核心原则）

**固件是唯一的安全兜底，Linux 侧的任何机制都只是“更快的上层保护”和“控制权仲裁”。**

```
L2  car_mission   任务超时 / Cancel / fault 中止 → 通过网关发零速（响应最快，但依赖进程存活）
L1  car_gateway   令牌租约、odom 看门狗 → 发零速；gateway 崩溃时无人发零速
L0  ESP32 固件    独立于 micro-ROS 任务的 10ms 实时看门狗：超时没收到合法指令 → 本地刹车（最后一道，必须始终成立）
```

## 2. 总体架构

```
                    ESP32-S3 (FreeRTOS, 10 ms 实时环)                Ubuntu 22.04 VM
              ┌────────────────────────────────────┐      ┌─────────────────────────────────────┐
              │ speed_task 10ms：速度环/外环/航向    │      │            car_host（ROS 2 工作空间） │
              │ odom.c 融合 IMU yaw                 │      │                                     │
              │ micro-ROS client (WiFi)             │      │  ┌─ car_gateway（C++17）──────────┐  │
              │  /cmd_vel /coast /fault_clear  ◄────┼──────┼──┤ 唯一 /cmd_vel 发布者（20Hz）    │  │
              │  /odom /battery_voltage /status ────┼──────┼──┤ 指令仲裁 + 看门狗 + 安全状态机  │  │
              └────────────────────────────────────┘      │  └───────────────▲─────────────────┘  │
                         ▲  UDP → 主机 192.168.x.x:8090    │                  │ 进程内接口 / action │
                         │  (VMware NAT 转发到 VM:8090)     │  ┌───────────────┴─────────────────┐  │
                    micro_ros_agent (UDP 8090)              │  │ car_mission：任务引擎            │  │
                                                            │  │  Action /run_mission（S1~S5）   │  │
                                                            │  │  闭环判定、超时、取消、提前量    │  │
                                                            │  └───────────────▲─────────────────┘  │
                                                            │  ┌───────────────┴─────────────────┐  │
                                                            │  │ car_recorder：环形缓冲 + SQLite   │  │
                                                            │  │ 历次验收结果 / 故障黑匣子          │  │
                                                            │  └───────────────▲─────────────────┘  │
                                                            │  ┌───────────────┴─────────────────┐  │
                                                            │  │ car_web：REST + WebSocket + 页面  │  │
                                                            │  └───────────────▲─────────────────┘  │
                                                            └──────────────────┼────────────────────┘
                                                            carctl CLI / 浏览器 / curl
```

**一条铁律：`/cmd_vel` 只有 `car_gateway` 一个发布者。** 任务引擎、Web 面板、CLI 都只能向网关“申请速度”，由网关统一做安全校验、限幅、看门狗和最终发布，避免多发布者互相打架。

## 3. 节点 / 模块设计

### 3.1 `car_gateway`（核心，单进程内多线程）

| 职责 | 说明 |
|---|---|
| 订阅 `/odom` `/status` `/battery_voltage` | 记录 `steady_clock` 到达时间；维护链路健康（odom 新鲜度、电压、fault 位） |
| 唯一 `/cmd_vel` 发布者 | 20 Hz 固定节拍 timer 发布；每帧都发（含零速），保证固件 500 ms 超时不会误触发 |
| 指令仲裁 | 控制权令牌（token）：同一时刻只有 mission 或 manual 一方有控制权；令牌带租约（如 300 ms），过期自动回收 |
| 上层看门狗（快停，不是唯一安全层） | 以下任一条件 → 立即连续发零速并锁存：① `/odom` 超过 300 ms 没来；② `/status` bit1=1；③ 控制令牌过期；④ 指令越界被拒。**gateway 自己崩了/卡死时发不出零速，靠 3.5 的固件 L0 看门狗兜底** |
| 令牌租约的定位 | 只做控制权仲裁（防 mission / manual 抢控制、防上游失联后残留指令），**不当作安全机制**；真正的急停由 L0 固件看门狗保证 |
| 状态机 | `OFFLINE → IDLE → ARMED → RUNNING → FAULT`；暴露为服务 `/get_state` 或 internal API |
| 原点对齐 | 启动/任务前若刚上电，发一条极小非零指令触发固件原点重置，确认 `/odom` 归零后再允许运动 |
| 参数 | 通过 YAML 配置：限幅、超时、发布频率、看门狗阈值 |

低电语义（评审确认）：`/status` bit0=低电只作为遥测状态上报，不拦截手动/任务运动，板载蜂鸣器负责低压提示；只有 bit1=`fault` 才锁存零速并中止任务。

并发模型：`rclcpp::Node` 使用 `MultiThreadedExecutor`，订阅回调、20 Hz timer、HTTP 请求线程共享状态时用 `std::mutex + std::lock_guard` 保护；实时安全相关的发布放在独立 callback group 的高优先级 timer 上，避免被慢回调阻塞。

### 3.2 `car_mission`（任务引擎）

- 提供 ROS 2 **Action** `/run_mission`（比 Service 多反馈/可取消，面试可讲 Action vs Service 取舍）。
- **Action 服务端三条硬规则（必须按这个写）：**
  1. `handle_accepted` 里只把 goal handle 入队并 notify，**绝不同步执行任务**；执行体放到独立 worker 线程（或独立 callback group + MultiThreadedExecutor 的专门线程），否则任务执行期间 cancel 请求进不来。
  2. 每条退出路径（成功、异常、超时、cancel、fault、启动失败）都必须且只能调用一次终态：`succeed()/abort()/canceled()`。实现上收敛到唯一的 `finish(result, code)` 出口或 RAII finalizer 兜底，并用测试覆盖所有分支。
  3. 客户端超时 ≠ 车已停：超时后的顺序固定为 **发 cancel → 等 cancel 响应 → 等终态（带新 deadline）**；如果取消/终态也拿不到，调网关 revoke 令牌/急停接口；最后一道仍是固件看门狗。测试里要专门模拟“服务端不回”的情况。
- 内置默认动作序列（六段回原点版，替代原 `motion_test.py` 五段）：
  - S1 前移 0.50 m → S2 左横移 0.50 m → S3 右横移 0.50 m → S4 后退 0.50 m（回原点） → S5 原地左转 360° → S6 原地右转 360°；每轮结束停车，人工复位并确认后再跑下一轮。
- 每阶段用 `/odom` 增量投影到车体系累计 `fwd/lat/dyaw`，与 Python 版同算法；支持：
  - 超时中止、`/status` fault 立即中止、Action cancel；
  - `turn_lead_s = 0.18` 提前量（停止条件 `dyaw + max(0, odom.wz)×lead ≥ target`）；
  - 停稳 0.6 s 期间继续累计，上报“停稳后的真实值”；
  - 每阶段结束发 feedback（阶段号、进度、实测值），最终 result 返回完整结果表；
  - 支持 `repeats` 参数连续跑 N 轮，每轮之间停顿，结果交给 recorder 入库/统计。
- 参数全部走 YAML：目标距离、速度、`turn_lead_s`、`settle_s`、超时系数。

### 3.3 `car_recorder`（数据与持久化）

- 内存环形缓冲：模板 `RingBuffer<T, N>`（`N` 编译期常量，固定容量，`std::atomic` head/tail 实现单生产者单消费者），保存最近 30 s 的 10 Hz odom/status 快照。
- 后台写线程：`std::thread` + `std::mutex` + `std::condition_variable`，每 100 ms 批量事务写 SQLite，避免阻塞回调。写连接只归写线程独占，读连接单独只读打开。
- **SQLite 关键配置（都要显式写进代码）：**
  - `PRAGMA journal_mode=WAL;`（持久设置）+ `PRAGMA synchronous=NORMAL;`（WAL 下崩溃安全，比 FULL 快）
  - `PRAGMA wal_autocheckpoint=0;` 关闭自动 checkpoint，由写线程在空闲时或 WAL 超过阈值（如 8~16 MB）时手动 `sqlite3_wal_checkpoint_v2(..., SQLITE_CHECKPOINT_PASSIVE, ...)`，避免 checkpoint 卡住主链路
  - `PRAGMA busy_timeout=5000;` `PRAGMA foreign_keys=ON;`
  - 数据库必须放本地磁盘（VM 的 ext4），**不能放 VMware 共享文件夹（hgfs）/ NFS / SMB**
  - 读连接禁止长事务（短查询用完即关/重置），否则 WAL 无法 checkpoint、`.db-wal` 无限膨胀；写线程顺带监控 wal 文件大小
  - 验收结果提交后才向 Action/HTTP 返回成功；普通遥测允许丢最后 ≤100 ms（NORMAL 语义）
- SQLite 表：
  - `runs(id, started_at, finished_at, repeats, params_json, summary_json)`
  - `stages(run_id, run_idx, stage_no, name, target, actual, elapsed_s, end_x, end_y, end_yaw, ok, aborted)`
  - `samples(run_id, t_ms, x, y, yaw, vx, vy, wz, volt, status)`（采样可降频或按需开启）
  - `events(id, ts, level, kind, detail)`（fault、超时、断链、取消）
- 故障黑匣子：fault 触发时把环形缓冲最近 N 秒 + 事件落盘，供事后复盘。
- 导出：`carctl report` 输出统计表（每阶段 均值/σ/最大值/误差）与 CSV。

### 3.4 `car_web` + `carctl`

- 实现（M3 已完成）：`cpp-httplib` 0.72.0（header-only，含 WebSocket）+ `nlohmann/json` v3.11.3，均放在 `third_party/` 并附许可证；`car_web` 可执行在 `src/car_web_node.cpp`，纯逻辑拆在 `web_state.hpp / telemetry_cache.hpp / live_frame.hpp / mission_bridge.* / web_db.*`。
- REST API（默认 `127.0.0.1:8080`）：

| 方法 | 路径 | 功能 |
|---|---|---|
| GET | `/` | 单文件控制台页面（无 CDN，断网可用） |
| GET | `/api/status` | 双链路、遥测、任务状态/进度、WS 连接数、DB 路径（与 WS 帧同结构） |
| GET | `/api/link` | 链路诊断（`robot_link / odom_timeout_ms / odom_age_ms / telemetry`） |
| POST | `/api/cmd` | 手动速度 `{vx,vy,wz,lease_ms}`（经网关 `source=manual`） |
| POST | `/api/stop` | 急停：取消任务 + revoke 令牌；返回 `stop_requested / cancel_requested / revoke_ok / terminal_confirmed / mission_state`，不宣称物理已停 |
| POST | `/api/mission` | 触发验收 `{repeats,dist_m,scale}`，立即返回 202（异步，不阻塞 HTTP 线程；冲突返回 409 `mission_conflict`） |
| POST | `/api/mission/cancel` | 只发取消请求并返回 202，终态需轮询 `/api/status` 或等 WS 帧 |
| GET | `/api/runs`、`/api/runs/{id}`、`/api/stats`、`/api/incidents` | 历史验收结果、统计（仅 succeeded 轮次）与黑匣子事件（只读 SQLite） |
| WS | `/ws/live` | 10 Hz 推送位姿/电压/任务进度（最新帧槽位 + 每连接独立发送循环，默认上限 4 连接） |

- 静态页面 `web/index.html`（单文件、原生 JS、无 CDN）：实时遥测、双链路状态、六段任务控制与进度、按住式手动控制、急停、Canvas 轨迹、统计/轮次/黑匣子面板；WS 断线指数退避重连并降级 REST 轮询。
- `carctl` CLI：原有 `bench / report / incidents` 保留；新增 `carctl web` HTTP 远端子命令（`src/carctl_web.cpp` + `include/car_host/carctl_web.hpp`）：
  - `status`：GET `/api/status` 打印双链路/遥测/任务/Web/DB；
  - `run [--repeats N] [--dist M] [--scale S] [--follow] [--timeout S]`：POST `/api/mission`，`--follow` 轮询 `/api/status` 打印 S1~S6 进度（转向按度显示）；Ctrl+C 发 cancel 并以 130 退出；终态 `success && terminal_confirmed` 才返回 0；
  - `cancel`：POST `/api/mission/cancel`；`stop`：POST `/api/stop`，打印 `cancel_requested / revoke_ok / terminal_confirmed` 与“不宣称物理已停”说明；
  - `report [--last N] [--csv FILE]`：GET `/api/stats`，输出阶段统计与可选汇总 CSV；
  - 统一 `--url` / 环境变量 `CAR_WEB_URL`，默认 `http://127.0.0.1:8080`；复用 `web_state.hpp` 校验参数；错误分类退出码（参数 2、连接/HTTP 1）。
- Launch：`real_m3.launch.py` 启动 `car_gateway / car_mission / car_recorder / car_web` 四个真实节点，要求外部 `micro_ros_agent` 已在同一 `ROS_DOMAIN_ID` 运行；默认库 `~/esp32_ros/data/car.db`、监听 `127.0.0.1:8080`、`turn_lead_s=0.18`。开发期假车脚手架（`fake_car_node`、`fake_m1/m2/m3/smoke.launch.py`、假车验收脚本）已在 M3 全功能验收后拆除，不再随包安装。

**M3 实现约束（评审后定稿）：**
- WebSocket：cpp-httplib 每条连接独占线程且 `send()` 阻塞；实现采用“最新帧槽位 + 每连接 handler 线程”：10 Hz 定时器只生成已序列化 JSON 写入 `LiveFrameSlot`，连接线程以 50 ms 读超时醒来检查 `seq` 后发送，慢客户端只拖慢自己，不遍历连接列表全局 send；WS 连接数上限默认 4；线程池默认 24 且不低于 `max_ws_clients+6`；服务端 10 s ping、最多 2 次 missed pong、2 s 写超时。
- Action 取消：`MissionBridge` 显式状态机 `idle / starting / running / cancel_requested / terminated / cancel_unconfirmed`；`cancel_goal_async` 成功只代表受理，继续等 result 回调并设 5 s 超时；超时进入 `cancel_unconfirmed` 且拒绝新任务；`/api/stop` 只报告 cancel/revoke 调用结果与 `terminal_confirmed`，物理停止由网关租约 + 固件看门狗兜底。
- 锁粒度：`TelemetryCache` 只在锁内拷贝快照结构体，JSON 序列化和 SQLite 查询全部在锁外；WebSocket 槽位只保存已序列化帧的 `shared_ptr`。
- SQLite：recorder 已启用 WAL + `synchronous=NORMAL`（已单测）；web 每次查询新建 `SQLITE_OPEN_READONLY` 连接并设 `query_only=ON` + `busy_timeout=2000ms` + `temp_store=MEMORY` + `cache_size=-2000`，查完即关，错误返回明确 JSON。
- 输入校验：`web_state.hpp` 纯逻辑层，不含 httplib/sqlite3 符号；统一校验并返回 400 + 字段名，数值必须有限且在范围内；HTTP 边界兜底捕获 `json::exception`/`std::exception`。请求体 >16KB 由 cpp-httplib `set_payload_max_length(16KB)` 在进入处理函数前拒绝，返回 HTTP 413 空 body；≤16KB 内的非法 JSON/字段返回 400 `{error,message,field?}`。
- 遥测与低电：odom 超过 500ms 未更新时 `robot_link=false`；低电只做状态上报、不拦截运动，fault 才锁存零速。
- 前端：状态栏分别显示 `web_link`（浏览器↔car_web）与 `robot_link`（car_web↔机器人 odom 心跳），WS 断线指数退避重连并降级 REST 轮询。
- 暴露面：默认 `127.0.0.1:8080`（仅本机；Windows 浏览器用 SSH 隧道访问），局域网访问需显式传 `bind_host:=0.0.0.0`，页面无鉴权，README 已明示风险。

**M3 验收记录（2026-12-25，隔离域全功能验收后拆除假车脚手架）：**
- `colcon build --symlink-install --packages-select car_host` 通过；拆除假车脚手架后重新构建并回归：11 个测试可执行 / 57 个 gtest 用例全部通过（`colcon test-result` 68 tests, 0 failures, 0 errors, 0 skipped）。
- 假车脚手架拆除前在隔离域完成全功能验收 **27/27 通过**，覆盖：静态页（44436 字节、无外部 CDN、esprima 解析通过）、遥测 10Hz、只读 SQLite/查询校验、任务参数校验、手动速度校验、WebSocket 10Hz 与 4 连接上限（第 5 个 `too_many_ws_clients`）、慢客户端隔离、六段任务成功、取消、急停、odom 断流双链路分离、`carctl web` 全子命令与退出码、任务中后台并发只读 SQLite 3902 次 0 失败、WAL `integrity_check=ok` 与优雅退出 TRUNCATE 无残留、取消未确认兜底、fault/低电注入。
- 关键语义已验证：`/api/stop` 不宣称物理已停；取消超时 5s 进入 `cancel_unconfirmed` 并拒绝新任务；任务中重复启动/手动控制 409；成功轮不写 `incidents`；请求体 >16KB 由 HTTP 层返回 413 空 body，≤16KB 非法 JSON/字段返回 400 且带 `field`；低电仅上报、fault 才锁存零速；默认只监听 `127.0.0.1`。
- 真车网页流程冒烟（历史记录，混源测试，仅证明链路）：开发期假车栈曾与真车 `micro_ros_agent` 同处默认 `ROS_DOMAIN_ID=0`，导致真车被实际驱动、真假 `/odom /battery_voltage` 混源（odom 32 Hz、电池 7.40/7.78 V 跳变、统计失真）；网页首屏、任务、手动控制、急停取消、WS 断线重连、输入校验均通过，`car.db` 未改动。结论：链路通，但数据不可作精度依据；真实精度以三轮实车验收为准。
- 脚手架已拆除：`src/fake_car_node.cpp`、CMake 假车目标/安装项、`launch/fake_m1/m2/m3/smoke.launch.py`、`scripts/m3_ws_check.py`、`scripts/m3_accept.py`、`config/car_params.yaml` 的 `fake_car` 段、README/设计文档假车操作说明均已移除；`car_gateway / car_mission / car_recorder / car_web / carctl`、`real_m3.launch.py` 与全部单元测试保留。此前 SIL 假车验收结果只作为开发历史记录，不替代真机精度。
- 遗留：机械精度待后续处理；真车无混源只读/低速复验待做。

### 3.5 固件侧安全补丁（唯一必须改固件的地方）

现状复查：`main.c` 的 `odom_timer_callback`（跑在 `micro_ros_task` 的 executor 里）有 `CMD_VEL_TIMEOUT_MS=500` 超时 → `speed_loop_stop(!s_coast)`；`cmd_vel_callback` 收到全零也立即 `speed_loop_stop(true)` 刹车。所以**“断流会停”是有的，但它和 micro-ROS 任务同生共死**——任务卡死、栈溢出、WiFi/agent 层阻塞都可能让这段代码不执行。

补丁（约 20~30 行，控制算法零改动）：
- `cmd_vel_callback` 里先调用 `speed_loop_kick()`：只写一个 `volatile int64_t s_last_kick_us = esp_timer_get_time()`。
- `speed_task`（10 ms 实时任务，core1）每个周期开头检查：若 `s_enabled && (now - s_last_kick_us) > WATCHDOG_US`（建议 300 ms，可配 250~400 ms）→ `speed_loop_stop(true)` 并打印/置链路失联标志；新的非零指令到来再重新 `set_running(true)`。
- 原 500 ms 超时判断保留或统一改为 300 ms（两处阈值一致，避免语义分叉）；这样即使 `micro_ros_task` 整体挂死、WiFi 断了、agent 被 kill、gateway 崩溃，10 ms 任务仍会本地刹车。
- 验证方式：真机跑起来后 `pkill -f "[m]icro_ros_agent"` 或在任务中 `kill -9 car_gateway`，车必须在 ≈300 ms 内停下（作为 M1 的必测项，必须真机验证）。

## 4. C++ 要点映射（速成对照表）

| 工程里用到的 C++ 特性 | 用在哪 | 对比 C 的理解 |
|---|---|---|
| 类 + 继承 `public rclcpp::Node`、`override` | 每个节点类 | C 的结构体 + 函数指针表 |
| RAII、`std::unique_ptr` / `shared_ptr`、`make_shared` | 节点/对象生命周期 | 手动 malloc/free，析构自动释放 |
| lambda + 捕获 `[this](const Msg::SharedPtr msg){...}` | 所有订阅/定时器回调 | C 的函数指针 + void* ctx |
| `std::function` / `std::bind` | action 回调、回调表 | 通用函数指针包装 |
| 模板 `template<typename T, size_t N> class RingBuffer` | 环形缓冲 | 宏 + 强转，或每种类型写一遍 |
| STL 容器与算法：`std::vector/array/string/optional`、`std::clamp`、range-for | 数据缓存、结果统计 | 手写数组/链表/字符串函数 |
| 移动语义、`std::move`、值传递 vs 引用传参（`const T&`） | 发布消息、保存结果 | 结构体拷贝/指针 |
| `std::chrono` + `steady_clock` | 看门狗、频率统计、耗时分位数 | `clock_gettime` |
| `std::mutex` + `lock_guard`/`unique_lock`、`condition_variable`、`std::atomic`、`std::thread` | 网关共享状态、记录线程、无锁队列索引 | `pthread` 系列 |
| `enum class`、命名空间 | 状态机、模块隔离 | enum + 前缀命名 |
| `auto`、`nullptr`、`std::string_view` | 日常写法 | — |

rclcpp 要掌握的概念：`create_publisher/subscription/timer/service`、`rclcpp_action`（server/goal handle）、QoS（`SensorDataQoS`/`Reliable`）、`MultiThreadedExecutor` 与 `CallbackGroup`、`NodeOptions`、参数声明 `declare_parameter/get_parameter`、launch 文件（Python launch 只是启动器，业务代码全是 C++）、`ament_cmake` + `colcon build`。

## 5. 工作空间与目录结构

```
~/esp32_ros/car_host_ws/
├── src/car_host/
│   ├── CMakeLists.txt / package.xml / README.md
│   ├── include/car_host/        # 纯逻辑头文件：ring_buffer / mission_math / mission_plan /
│   │                            # safety_core / recorder_db / web_state / telemetry_cache /
│   │                            # live_frame / mission_bridge / web_db / carctl_web 等
│   ├── src/
│   │   ├── car_gateway_node.cpp     # car_gateway 可执行
│   │   ├── car_mission_node.cpp     # car_mission（Action server）
│   │   ├── car_recorder_node.cpp    # car_recorder
│   │   ├── car_web_node.cpp         # car_web
│   │   ├── mission_bridge.cpp / web_db.cpp
│   │   ├── carctl_main.cpp / carctl_web.cpp   # carctl CLI + HTTP 远端子命令
│   ├── launch/real_m3.launch.py     # 真车四节点 launch
│   ├── config/car_params.yaml
│   ├── web/index.html               # 单文件控制台页面
│   └── test/                        # 11 个 gtest 可执行（57 个用例）
├── DESIGN.md （本设计文档）
└── README.md
```

构建：`source /opt/ros/humble/setup.bash && colcon build --packages-select car_host && source install/setup.bash`

## 6. 测试与质量

- gtest 单测：11 个测试可执行 / 57 个用例（RingBuffer 回绕与并发、阶段判定/投影/提前量、安全状态机/令牌过期/fault/断链、SQLite PRAGMA/索引/事务/checkpoint、web 状态校验、遥测缓存、只读查询、`carctl web` 格式化与 URL 解析）；`colcon test-result` 68 tests, 0 failures, 0 errors, 0 skipped。
- 开发期曾用 SIL 假车联调接口、Action 生命周期、取消→终态、黑匣子、HTTP/WebSocket；2026-12-25 完成隔离域全功能验收（27/27）后已按计划拆除假车脚手架，仓库与安装目录不再包含 `fake_car_node`、假车 launch 和假车脚本。SIL 结果只作为历史开发验证，不作为实车精度依据。
- 真机必须验证（任何仿真替代不了）：ESP32 10ms 固件看门狗（杀 agent/gateway/断 WiFi 后 ≤300 ms 停车）、WiFi 抖动/丢包与 odom 到达周期、电机死区/打滑、IMU 漂移、`turn_lead_s=0.18s` 实测标定、原点重置时机、三轮实车精度。
- 编译：`-Wall -Wextra -Werror`；真车验收使用 `carctl bench --runs 1` 每轮人工复位确认，记录 `/odom` 到达周期抖动、指令到动作延迟。
- 机械前提（2026-12-25）：右后轮来自不同批次，存在轴向旷量与轻微内倾；在紧固/换件/左右互换排除前，S1/S4 的过冲离散和横摆数据只作基线，不做软件单轮硬补偿。

## 7. 里程碑（实际状态：M0~M3 已完成，M0.5 已烧录并真机验证，假车脚手架已拆除）

| 阶段 | 内容 | 依赖硬件 |
|---|---|---|
| M0（已完成） | 建包、CMake/package.xml、RingBuffer + mission 判定 gtest、`car_gateway` 网关骨架；开发期曾带 SIL 假车，M3 验收后已拆除 | 否（但固件看门狗补丁可以先写好待烧） |
| M0.5（已完成） | 固件补丁（3.5 看门狗下沉，~30 行）：已烧录并真机验证“杀 agent / 杀 gateway → ≈300 ms 内停车” | 烧录需真机 |
| M1（已完成） | `car_gateway` 完整安全逻辑 + `car_mission` Action 引擎（S1~S6）+ 原点对齐；接实车验证并完成三轮六段验收 | 是 |
| M2（已完成） | `car_recorder` SQLite + 黑匣子 + `carctl bench/report/incidents` 统计 | 是 |
| M3（已完成） | `car_web`（C++ / cpp-httplib + nlohmann/json + WebSocket）+ 单页面板 + `real_m3.launch.py` + `carctl web` HTTP 远端子命令 | 否（已经在隔离域全功能验收，并做真车流程冒烟） |

## 8. 简历可写的点（克制版，数字待实测填）

- 四轮全向底盘 · Linux 上层服务（C++17 / ROS 2 Humble / ESP32-S3）：用 rclcpp 实现网关、任务引擎与遥测服务，MCU 守 10 ms 实时环，Linux 负责调度与可观测性。
- 设计单发布者指令仲裁 + 令牌租约 + odom 看门狗，断链/故障时自动零速锁存；用 ROS 2 Action 实现可取消、带反馈的六段自动验收（闭环判定 + 转向提前量）。
- 用环形缓冲 + SQLite（WAL，批量事务）+ 后台写线程记录历次验收，REST/WebSocket 面板实时展示；gtest 单测回归 + 隔离域全功能联调验收。
- 面试钩子：为什么 `/cmd_vel` 只允许一个发布者；Action vs Service；MultiThreadedExecutor 与 callback group；看门狗为什么用单调时钟；SQLite 写入如何不阻塞回调；QoS 选择。