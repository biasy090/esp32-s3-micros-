#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
vm_motion_test.py — 底盘动作测试脚本（用 /odom 做每段的终止条件）

序列（默认参数）:
  S1 直行       vx=+0.20 m/s          直到前进 0.50 m
  S2 后退       vx=-0.20 m/s          直到后退 0.50 m（应回到起点）
  S3 左横移     vy=+0.20 m/s          直到左移 0.50 m
  S4 原地左转   wz=+0.80 rad/s        直到转过 360°
  S5 左弯 90°   vx=0.15 + wz=0.50     转弯半径 0.30 m，直到转过 90°

用法:
  source /opt/ros/humble/setup.bash
  python3 ~/esp32_ros/motion_test.py              # 跑完整序列
  python3 ~/esp32_ros/motion_test.py --check      # 只读 /odom /status，不动车
  python3 ~/esp32_ros/motion_test.py --scale 0.5  # 所有速度打五折（更慢更稳）
  Ctrl+C 随时中止，退出前会给车发零速

说明:
  - 距离/角度都以车上里程计 /odom 为准（脚本订阅它做反馈），所以轮子悬空也能跑通流程；
    落地实跑时再用卷尺量真实位移，和这里打印的 odom 读数对比，就是里程计误差。
  - /odom 是 10Hz 发布，停止判定最多滞后约 100ms（0.2 m/s 时约 2 cm），属正常。
  - 每段都有超时保护；/status bit1=1（固件保护锁存）会立即中止序列。
"""
import argparse
import csv
import datetime
import math
import os
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32

CMD_PERIOD = 0.05   # 20Hz 发指令（固件 500ms 收不到 cmd_vel 会自动停车）
SETTLE_S   = 0.6    # 每段结束后的停稳时间
# 转向提前量（秒）：等 odom 报“到 90°/360°”再发停，车已经因 10Hz 上报 + 通信 + 轮子减速
# 多转约 ω×0.18s（实测 0.5rad/s 多转 ~5°，0.87rad/s 多转 ~9.5°）。
# 所以按“已转角度 + 当前角速度×提前量”提前发零速，停稳后实际角度≈目标。
TURN_LEAD_S = 0.18


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def deg(rad):
    return math.degrees(rad)


class MotionTest(Node):
    def __init__(self):
        super().__init__('motion_test')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(Int32, 'status', self._on_status, 10)
        self.x = self.y = self.yaw = 0.0
        self.vx = self.vy = self.wz = 0.0
        self.has_odom = False
        self.fault = False
        self.low = False

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.vx = msg.twist.twist.linear.x
        self.vy = msg.twist.twist.linear.y
        self.wz = msg.twist.twist.angular.z
        self.has_odom = True

    def _on_status(self, msg):
        self.fault = bool(msg.data & 2)
        self.low = bool(msg.data & 1)

    def cmd(self, vx, vy, wz):
        m = Twist()
        m.linear.x = float(vx)
        m.linear.y = float(vy)
        m.angular.z = float(wz)
        self.pub.publish(m)

    def wait_odom(self, timeout_s):
        t0 = time.monotonic()
        while not self.has_odom and time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.has_odom

    def hold_zero(self, sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            self.cmd(0.0, 0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=CMD_PERIOD)


def check_only(node, seconds=3.0):
    """--check：只读 /odom 和 /status，不发任何运动指令。"""
    if not node.wait_odom(5.0):
        print("没有收到 /odom：确认 micro-ROS agent 已启动、板子显示 Connected agent")
        return 1
    print("收到 /odom，采样 %.1fs ..." % seconds)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
        print("x=%+.3f y=%+.3f yaw=%+7.2f° | vx=%+.2f vy=%+.2f wz=%+.2f | status: fault=%s low=%s" % (
            node.x, node.y, deg(node.yaw), node.vx, node.vy, node.wz, node.fault, node.low))
        time.sleep(0.3)
    return 0


def run_stage(node, name, target_str, vx, vy, wz, stop_fn, timeout_s,
              writer, t_start, stage_no, args):
    """跑一段：20Hz 发指令 + 用 /odom 增量累计进度，满足 stop_fn 或超时/故障则停。"""
    px, py, pyaw = node.x, node.y, node.yaw
    fwd = lat = dyaw = 0.0
    t0 = time.monotonic()
    last_cmd = 0.0
    ok = False
    aborted = ""

    while True:
        now = time.monotonic()
        if now - last_cmd >= CMD_PERIOD:
            node.cmd(vx, vy, wz)
            last_cmd = now
        rclpy.spin_once(node, timeout_sec=0.02)

        # 把世界系增量投影到当前车体系：fwd 沿车头，lat 向左
        dx = node.x - px
        dy = node.y - py
        c, s = math.cos(node.yaw), math.sin(node.yaw)
        fwd += dx * c + dy * s
        lat += -dx * s + dy * c
        dyaw += wrap_pi(node.yaw - pyaw)
        px, py, pyaw = node.x, node.y, node.yaw

        if writer is not None:
            writer.writerow([
                "%.3f" % (now - t_start), stage_no, name,
                "%.4f" % node.x, "%.4f" % node.y, "%.2f" % deg(node.yaw),
                "%.3f" % node.vx, "%.3f" % node.vy, "%.3f" % node.wz,
            ])

        if node.fault:
            aborted = "保护锁存(/status bit1=1)"
            break
        if stop_fn(fwd, lat, dyaw):
            ok = True
            break
        if now - t0 > timeout_s:
            aborted = "超时 %.1fs" % timeout_s
            break

    # 段末停车：发零速 + 等车停稳，同时继续收 odom 并累计（上报“停稳后的真实结果”，
    # 而不是发停那一刻的数，否则表里的 91.4° 和实际车头 95° 对不上）
    t_stop_cmd = time.monotonic()
    last_cmd = 0.0
    while time.monotonic() - t_stop_cmd < SETTLE_S:
        now = time.monotonic()
        if now - last_cmd >= CMD_PERIOD:
            node.cmd(0.0, 0.0, 0.0)
            last_cmd = now
        rclpy.spin_once(node, timeout_sec=0.02)
        dx = node.x - px
        dy = node.y - py
        c, s = math.cos(node.yaw), math.sin(node.yaw)
        fwd += dx * c + dy * s
        lat += -dx * s + dy * c
        dyaw += wrap_pi(node.yaw - pyaw)
        px, py, pyaw = node.x, node.y, node.yaw
    elapsed = time.monotonic() - t0

    if node.fault:
        print("\n!! %s：%s，序列中止（用 teleop 按 r 或发 /fault_clear=true 清锁存后重跑）" % (name, aborted))
    elif aborted:
        print("\n!! %s：%s，本段中止" % (name, aborted))

    return {
        "name": name, "target": target_str, "ok": ok, "aborted": aborted,
        "fwd": fwd, "lat": lat, "dyaw": dyaw, "elapsed": elapsed,
        "end": (node.x, node.y, node.yaw),
    }


def main():
    ap = argparse.ArgumentParser(description="底盘动作测试：直行→后退→横移→自转→90°弯")
    ap.add_argument("--dist", type=float, default=0.50, help="直行/后退/横移的距离，默认 0.50 m")
    ap.add_argument("--scale", type=float, default=1.0, help="所有速度的缩放系数，默认 1.0")
    ap.add_argument("--check", action="store_true", help="只读 odom/status，不动车")
    ap.add_argument("--no-log", action="store_true", help="不写 CSV 日志")
    ap.add_argument("--log-dir", default=os.path.expanduser("~/esp32_ros/motion_test_logs"),
                    help="CSV 日志目录")
    args = ap.parse_args()

    # ---- 参数（速度都要乘 scale）----
    v     = 0.20 * args.scale   # 直行/后退/横移线速度 m/s
    w     = 0.80 * args.scale   # 原地自转角速度 rad/s
    arc_v = 0.15 * args.scale   # 90° 弯前进速度 m/s
    arc_w = 0.50 * args.scale   # 90° 弯角速度 rad/s（半径 = arc_v/arc_w = 0.30 m）
    dist  = args.dist

    rclpy.init()
    node = MotionTest()
    rc = 0

    try:
        if args.check:
            rc = check_only(node)
            return rc

        if not node.wait_odom(5.0):
            print("!! 5s 内没收到 /odom。先确认：agent 已启动 + 板子串口显示 Connected agent")
            return 1
        if node.fault:
            print("!! /status bit1=1：底盘保护锁存中。先清故障（teleop 按 r）再跑")
            return 1
        if node.low:
            print("!! 注意：/status bit0=1 低压报警，电量偏低，建议先充电")

        # ---- CSV ----
        writer = None
        fcsv = None
        if not args.no_log:
            os.makedirs(args.log_dir, exist_ok=True)
            path = os.path.join(args.log_dir,
                                "motion_test_%s.csv" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
            fcsv = open(path, "w", newline="")
            writer = csv.writer(fcsv)
            writer.writerow(["t_s", "stage_no", "stage", "x_m", "y_m", "yaw_deg", "vx", "vy", "wz"])
            print("日志: %s" % path)

        # ---- 阶段表 ----
        # (名称, 目标描述, vx, vy, wz, 停止条件, 超时)
        d2r = math.radians
        stages = [
            ("S1 直行", "前进 %.2f m" % dist, +v, 0.0, 0.0,
             lambda f, l, d: f >= dist,                 max(4.0, dist / v * 2.5 + 3.0)),
            ("S2 后退", "后退 %.2f m" % dist, -v, 0.0, 0.0,
             lambda f, l, d: f <= -dist,                max(4.0, dist / v * 2.5 + 3.0)),
            ("S3 左横移", "左移 %.2f m" % dist, 0.0, +v, 0.0,
             lambda f, l, d: l >= dist,                 max(4.0, dist / v * 2.5 + 3.0)),
            ("S4 原地左转", "左转 360°", 0.0, 0.0, +w,
             lambda f, l, d: d + max(0.0, node.wz) * TURN_LEAD_S >= d2r(360.0),
             max(6.0, d2r(360.0) / w * 1.8 + 3.0)),
            ("S5 左弯 90°", "左弯 90°", +arc_v, 0.0, +arc_w,
             lambda f, l, d: d + max(0.0, node.wz) * TURN_LEAD_S >= d2r(90.0),
             max(6.0, d2r(90.0) / arc_w * 1.8 + 3.0)),
        ]

        print("========== 运动测试开始（速度比例 scale=%.2f）==========" % args.scale)
        print("起始位姿: x=%+.3f y=%+.3f yaw=%+.2f°" % (node.x, node.y, deg(node.yaw)))

        t_start = time.monotonic()
        results = []
        for i, (name, target, vx, vy, wz, stop_fn, timeout_s) in enumerate(stages, start=1):
            print("\n[%s] 目标: %s  (vx=%+.2f vy=%+.2f wz=%+.2f, 超时 %.1fs)" % (
                name, target, vx, vy, wz, timeout_s))
            res = run_stage(node, name, target, vx, vy, wz, stop_fn, timeout_s,
                            writer, t_start, i, args)
            # 该阶段对应的“实测”值
            if name.startswith("S1"):
                res["actual_str"] = "前进 %.3f m" % res["fwd"]
            elif name.startswith("S2"):
                res["actual_str"] = "后退 %.3f m" % (-res["fwd"])
            elif name.startswith("S3"):
                res["actual_str"] = "左移 %.3f m" % res["lat"]
            else:
                res["actual_str"] = "左转 %.1f°" % deg(res["dyaw"])
            results.append(res)
            print("    实测: %s  用时 %.2fs  终点 x=%+.3f y=%+.3f yaw=%+.2f°  %s" % (
                res["actual_str"], res["elapsed"],
                res["end"][0], res["end"][1], deg(res["end"][2]),
                "OK" if res["ok"] else "未达标/中止"))
            if res["aborted"]:
                print("    序列因异常停止")
                break

        # ---- 汇总表 ----
        print("\n========== 结果汇总 ==========")
        print("%-12s %-12s %-14s %-8s %s" % ("阶段", "目标", "实测(odom)", "用时", "结束位姿(x, y, yaw)"))
        for r in results:
            print("%-12s %-12s %-14s %6.2fs  (%+.3f, %+.3f, %+.2f°)" % (
                r["name"], r["target"], r["actual_str"], r["elapsed"],
                r["end"][0], r["end"][1], deg(r["end"][2])))
        print("最终位姿: x=%+.3f m  y=%+.3f m  yaw=%+.2f°" % (
            node.x, node.y, deg(node.yaw)))
        print("说明: 以上距离/角度来自车载里程计 /odom；落地实跑请同时用卷尺/胶带量真实位移做对比。")

        if fcsv is not None:
            fcsv.close()

    except KeyboardInterrupt:
        print("\n已中断（Ctrl+C）")
    finally:
        # 退出前务必发零速停车
        try:
            for _ in range(5):
                node.cmd(0.0, 0.0, 0.0)
                time.sleep(0.02)
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass

    return rc


if __name__ == "__main__":
    raise SystemExit(main())