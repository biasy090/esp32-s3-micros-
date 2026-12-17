#!/usr/bin/env python3
# ground_matrix.py — 落地实跑判别矩阵（非交互，按段自动发 cmd_vel）
# 目的：区分"麦轮 O 型装法 / 辊子手性与公式不符"与"接线索引对调"。
# 每段低速，先架空跑一遍确认轮速图案，再放平地观察车身实际动作。
# 用法：
#   1) 先起串口抓取：python3 vm_serial_cap.py /dev/ttyUSB0 18 /tmp/matrix.log
#   2) 另起终端：source /opt/ros/humble/setup.bash && python3 ground_matrix.py
# 现场观察并记录每段车身是"直行 / 横移 / 自转 / 平移画花"。
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# (label, vx m/s, vy m/s, wz rad/s, dur s)
STAGES = [
    ("S0 基线零速",          0.0,  0.0,  0.0, 2.0),
    ("S1 前进 vx=+0.25",     0.25, 0.0,  0.0, 3.0),
    ("S2 零速",              0.0,  0.0,  0.0, 2.0),
    ("S3 左横移 vy=+0.25",   0.0,  0.25, 0.0, 3.0),
    ("S4 零速",              0.0,  0.0,  0.0, 2.0),
    ("S5 逆时针自转 wz=+0.5",0.0,  0.0,  0.5, 3.0),
    ("S6 零速结束",          0.0,  0.0,  0.0, 1.0),
]


class Matrix(Node):
    def __init__(self):
        super().__init__('ground_matrix')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.tick)
        self.vx = self.vy = self.wz = 0.0

    def tick(self):
        m = Twist()
        m.linear.x = self.vx
        m.linear.y = self.vy
        m.angular.z = self.wz
        self.pub.publish(m)


def main():
    rclpy.init()
    node = Matrix()
    import threading
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    t0 = time.time()
    for label, vx, vy, wz, dur in STAGES:
        node.vx, node.vy, node.wz = vx, vy, wz
        print(f"[{time.time() - t0:6.1f}s] >>> {label}", flush=True)
        end = time.time() + dur
        while time.time() < end:
            time.sleep(0.05)

    node.vx = node.vy = node.wz = 0.0
    time.sleep(0.3)
    node.destroy_node()
    rclpy.shutdown()
    print("done", flush=True)


if __name__ == '__main__':
    main()
