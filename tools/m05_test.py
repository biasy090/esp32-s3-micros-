import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, Float32
from car_host.srv import SubmitCmd

import serial

PORT = "/dev/ttyUSB0"
SERIAL_LOG = "/tmp/m05_serial.log"
WZ_CMD = 0.30  # rad/s，原地慢转，安全

serial_lines = []
serial_lock = threading.Lock()
serial_stop = threading.Event()
reset_time = None


def serial_reader():
    global reset_time
    s = serial.Serial()
    s.port = PORT
    s.baudrate = 115200
    s.timeout = 0.05
    s.dtr = False
    s.rts = False
    s.open()
    # 明确复位板子一次，保证从干净 boot 开始；之后串口一直开着不再复位
    s.setDTR(False)
    s.setRTS(True)
    time.sleep(0.1)
    s.setRTS(False)
    reset_time = time.monotonic()
    buf = b""
    with open(SERIAL_LOG, "wb") as f:
        while not serial_stop.is_set():
            d = s.read(4096)
            if d:
                f.write(d)
                f.flush()
                now = time.monotonic()
                buf += d
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    txt = line.decode("utf-8", "replace").rstrip("\r")
                    with serial_lock:
                        serial_lines.append((now, txt))
    s.close()


def serial_since(t0, keywords=None):
    with serial_lock:
        out = [(t, l) for (t, l) in serial_lines if t >= t0]
    if keywords:
        out = [(t, l) for (t, l) in out if any(k in l for k in keywords)]
    return out


def serial_has_since(t0, needle):
    return any(needle in l for t, l in serial_since(t0))


class Driver(Node):
    def __init__(self):
        super().__init__("m05_test_driver")
        self.odom = None
        self.odom_t = 0.0
        self.odom_events = []
        self.status = None
        self.status_t = 0.0
        self.batt = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.create_subscription(Int32, "/status", self.on_status, 20)
        self.create_subscription(Float32, "/battery_voltage", self.on_batt, 20)

        self.cli = self.create_client(SubmitCmd, "/car_gateway/submit_cmd")
        self.keeper = False
        self.keeper_ok = 0
        self.keeper_fail = 0
        self.last_accepted_t = 0.0
        self.timer = self.create_timer(0.05, self.tick)

    def on_odom(self, msg):
        now = time.monotonic()
        self.odom = msg
        self.odom_t = now
        tw = msg.twist.twist
        self.odom_events.append((now, tw.angular.z, tw.linear.x, tw.linear.y))
        if len(self.odom_events) > 500:
            self.odom_events = self.odom_events[-250:]

    def on_status(self, msg):
        self.status = msg.data
        self.status_t = time.monotonic()

    def on_batt(self, msg):
        self.batt = msg.data

    def tick(self):
        if not self.keeper:
            return
        if not self.cli.service_is_ready():
            self.keeper_fail += 1
            return
        req = SubmitCmd.Request()
        req.source = "manual"
        req.vx = 0.0
        req.vy = 0.0
        req.wz = WZ_CMD
        req.lease_s = 0.30
        fut = self.cli.call_async(req)
        fut.add_done_callback(self.on_submit_resp)

    def on_submit_resp(self, fut):
        try:
            res = fut.result()
            if res.accepted:
                self.keeper_ok += 1
                self.last_accepted_t = time.monotonic()
            else:
                self.keeper_fail += 1
        except Exception:
            self.keeper_fail += 1

    def odom_fresh(self, max_age=0.5):
        return self.odom is not None and (time.monotonic() - self.odom_t) < max_age


def spin_for(node, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)


def wait_until(node, cond, timeout_s, desc):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.02)
        if cond():
            return True
    print(f"WAIT_TIMEOUT: {desc} ({timeout_s}s)")
    return False


def start_gateway(logname="/tmp/m05_gateway.log"):
    env = os.environ.copy()
    log = open(logname, "w")
    p = subprocess.Popen(
        ["ros2", "run", "car_host", "car_gateway"],
        stdout=log,
        stderr=subprocess.STDOUT,
        env=env,
        preexec_fn=os.setsid,
    )
    return p


def kill_gateway(p):
    if p is not None and p.poll() is None:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            p.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            pass


def print_serial_between(title, t0, t1, keywords=None):
    lines = [(t, l) for (t, l) in serial_since(t0) if t <= t1]
    if keywords:
        lines = [(t, l) for (t, l) in lines if any(k in l for k in keywords)]
    print(f"--- {title} ---")
    if not lines:
        print("(no matching serial lines)")
    for t, line in lines:
        print(f"  serial {t - t0:+.3f}s | {line}")


def wait_board_ready(node, t_reset, timeout_s):
    print(f"WAIT: board boot + selftest + micro-ROS connect (up to {timeout_s:.0f}s)...")
    t0 = time.monotonic()
    end = t0 + timeout_s
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        ready = serial_has_since(t_reset, "ROS 接口就绪")
        if ready and node.odom_fresh(0.5) and node.status is not None and node.batt is not None:
            return True
        if int(time.monotonic() - t0) % 10 == 0:
            pass
    print("WAIT_TIMEOUT: board ROS ready")
    return False


def main():
    global reset_time
    # 0) 重启 agent（清掉旧会话，避免重连后 DDS 出现重复 /esp32_car）
    print("RESTART_AGENT (before test)...")
    subprocess.run(["bash", os.path.expanduser("~/run_agent_bg.sh")], check=False)
    time.sleep(1.5)

    th = threading.Thread(target=serial_reader, daemon=True)
    th.start()
    # 等 serial_reader 完成 open + 复位
    while reset_time is None:
        time.sleep(0.02)
    t_reset = reset_time
    print(f"SERIAL_RESET at t={t_reset:.3f}")

    rclpy.init()
    node = Driver()

    if not wait_board_ready(node, t_reset, 55.0):
        print("FAIL: real car not ready after reboot")
        return 2
    spin_for(node, 0.4)
    print(
        "CAR_READY: battery=%.2fV status=0x%x odom=(%.3f, %.3f, wz=%+.3f)"
        % (
            node.batt,
            node.status,
            node.odom.pose.pose.position.x,
            node.odom.pose.pose.position.y,
            node.odom.twist.twist.angular.z,
        )
    )
    print_serial_between("boot tail", t_reset, time.monotonic(), ["电池", "Connected agent", "ROS 接口就绪", "探针 RR 计数"])

    # 1) 启动网关
    gw = start_gateway("/tmp/m05_gateway_a.log")
    if not wait_until(node, lambda: node.cli.service_is_ready(), 8.0, "gateway submit_cmd service"):
        print("FAIL: gateway not ready")
        kill_gateway(gw)
        return 3
    spin_for(node, 0.4)

    # ================= TEST A: kill -9 car_gateway while spinning =================
    print("\n===== TEST A: kill -9 car_gateway（agent 仍在线）=====")
    node.keeper = True
    node.keeper_ok = 0
    node.keeper_fail = 0
    if not wait_until(
        node, lambda: node.odom_fresh(0.5) and abs(node.odom.twist.twist.angular.z) > 0.15,
        5.0, "car spinning |wz|>0.15 before Test A",
    ):
        print("FAIL: car did not start spinning in Test A")
        node.keeper = False
        kill_gateway(gw)
        return 4
    spin_for(node, 0.6)
    print(
        f"BEFORE_KILL: wz={node.odom.twist.twist.angular.z:+.3f} rad/s, "
        f"keeper_ok={node.keeper_ok}, keeper_fail={node.keeper_fail}"
    )
    t_a_kill = time.monotonic()
    kill_gateway(gw)
    t_a_kill_done = time.monotonic()

    spin_for(node, 2.0)
    node.keeper = False

    ev_a = [e for e in node.odom_events if e[0] > t_a_kill_done]
    stop_ev_a = next((e for e in ev_a if abs(e[1]) < 0.05), None)
    if stop_ev_a:
        print(
            "ODOM_STOP: +%.3fs after kill, wz=%+.3f | first events: %s"
            % (
                stop_ev_a[0] - t_a_kill_done,
                stop_ev_a[1],
                ", ".join("%+.2f@+%.2fs" % (e[1], e[0] - t_a_kill_done) for e in ev_a[:10]),
            )
        )
    else:
        print("ODOM_STOP: no events after kill! odom_fresh=%s, events=%d" % (node.odom_fresh(), len(ev_a)))
    print_serial_between(
        "TEST A serial [-0.3s, +1.5s] around gateway kill",
        t_a_kill - 0.3, t_a_kill + 1.5,
        ["看门狗", "超时", "刹车", "cmd_vel", "原点", "首条", "SPEED_LOOP", "CAR_ROS"],
    )
    spin_for(node, 0.4)

    # ================= TEST B: kill micro-ROS agent while spinning =================
    print("\n===== TEST B: kill -9 micro_ros_agent（网关仍在发 /cmd_vel）=====")
    gw = start_gateway("/tmp/m05_gateway_b.log")
    if not wait_until(node, lambda: node.cli.service_is_ready(), 8.0, "gateway restart service"):
        print("FAIL: gateway restart not ready")
        kill_gateway(gw)
        return 5
    if not wait_until(node, lambda: node.odom_fresh(0.4), 3.0, "odom fresh before Test B"):
        print("FAIL: odom not fresh before Test B")
        kill_gateway(gw)
        return 6
    spin_for(node, 0.3)

    node.keeper = True
    node.keeper_ok = 0
    node.keeper_fail = 0
    if not wait_until(
        node, lambda: node.odom_fresh(0.4) and abs(node.odom.twist.twist.angular.z) > 0.15,
        5.0, "car spinning |wz|>0.15 before Test B",
    ):
        print("FAIL: car did not spin in Test B")
        node.keeper = False
        kill_gateway(gw)
        return 7
    spin_for(node, 0.6)
    print(
        f"BEFORE_AGENT_KILL: wz={node.odom.twist.twist.angular.z:+.3f} rad/s, "
        f"keeper_ok={node.keeper_ok}, keeper_fail={node.keeper_fail}"
    )
    t_b_kill = time.monotonic()
    subprocess.run(["pkill", "-9", "-f", "micro_ros_agent"], check=False)
    print("AGENT_KILLED")
    spin_for(node, 2.0)
    node.keeper = False
    time.sleep(0.2)
    print_serial_between(
        "TEST B serial [-0.3s, +1.5s] around agent kill",
        t_b_kill - 0.3, t_b_kill + 1.5,
        ["看门狗", "超时", "刹车", "cmd_vel", "SPEED_LOOP", "CAR_ROS"],
    )

    # 清理 + 恢复：杀网关、重启 agent、复位板子，等重新连上
    kill_gateway(gw)
    spin_for(node, 0.2)
    print("\nCLEANUP: restart agent + reboot board...")
    subprocess.run(["bash", os.path.expanduser("~/run_agent_bg.sh")], check=False)
    time.sleep(1.5)
    # 通过当前已打开的串口复位板子
    # 用文件标记让清理简化：重启 serial 线程会重新 open+复位
    serial_stop.set()
    time.sleep(0.4)
    serial_stop.clear()
    reset_time = None
    th2 = threading.Thread(target=serial_reader, daemon=True)
    th2.start()
    while reset_time is None:
        time.sleep(0.02)
    t_reset2 = reset_time
    if wait_board_ready(node, t_reset2, 55.0):
        print("CLEANUP_OK: board rebooted and ROS ready again")
    else:
        print("CLEANUP_WARN: board not ready again; reset/power-cycle manually")
    print("TEST_DONE")
    return 0


rc = 1
try:
    rc = main()
finally:
    serial_stop.set()
    try:
        rclpy.shutdown()
    except Exception:
        pass
print("EXIT_CODE:", rc)
raise SystemExit(rc)