#!/usr/bin/env python3
# vm_teleop_keys.py v2：WASD 麦轮 teleop（锁存语义）
# w/s = vx ±s；a/d = vy ±s（REP-103 左正）；q/e = wz ±r；空格 = 零速（按模式刹车/滑行）
# j = 切换 滑行coast / 刹车brake（发布 /coast Bool）；f = 速度档循环 0.2→0.4→0.6
# ,/. = 角速度档 -/+（0.2~2.0）；Ctrl-C 退出（退出前发零速）
# 订阅 /fault：保护锁存时屏幕告警（键盘"失灵"的第一嫌疑）
import sys, os, termios, tty, select, threading, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32

SPEEDS = [0.2, 0.4, 0.6]

HELP = """
==== 麦轮键盘 teleop v2 ====
 w / s      : 前进 / 后退 (vx)
 a / d      : 左横移 / 右横移 (vy)
 q / e      : 左自转 / 右自转 (wz)
 空格       : 零速（刹车模式=抱死 / 滑行模式=自由滚）
 j          : 切换 滑行coast / 刹车brake（当前 %s）
 r          : 人工清除保护锁存（/fault_clear）
 f          : 速度档循环 0.2→0.4→0.6（当前 %.1f）
 , / .      : 角速度档 -/+（当前 %.1f）
 Ctrl-C     : 退出（退出前发零速）
 /status bit1=1 时屏幕告警：保护锁存，需复位板子；bit0=1 低压报警
============================
"""

class Teleop(Node):
    def __init__(self):
        super().__init__('teleop_keys')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.coast_pub = self.create_publisher(Bool, 'coast', 10)
        self.clear_pub = self.create_publisher(Bool, 'fault_clear', 10)
        self.create_subscription(Int32, 'status', self.on_status, 10)
        self.vx = self.vy = self.wz = 0.0
        self.si = 0
        self.r = 1.00
        self.coast = False
        self.fault = False
        self.low = False
        self.create_timer(0.1, self.tick)
        self.lock = threading.Lock()

    def on_status(self, m):
        fault = bool(m.data & 2)
        low = bool(m.data & 1)
        if fault and not self.fault:
            print('\n!! /status bit1=1：底盘保护锁存（卡死/饱和），键盘无效，需复位板子 !!')
        if low and not self.low:
            print('\n!! /status bit0=1：低压报警 WARN !!')
        self.fault = fault
        self.low = low

    def tick(self):
        m = Twist()
        with self.lock:
            m.linear.x, m.linear.y, m.angular.z = self.vx, self.vy, self.wz
        self.pub.publish(m)

    def set(self, vx=None, vy=None, wz=None):
        with self.lock:
            if vx is not None: self.vx = vx
            if vy is not None: self.vy = vy
            if wz is not None: self.wz = wz
            cur = (self.vx, self.vy, self.wz)
        print('\rcmd vx=%+.2f vy=%+.2f wz=%+.2f | s=%.1f r=%.1f %s%s   ' % (
            cur[0], cur[1], cur[2], SPEEDS[self.si], self.r,
            'coast' if self.coast else 'brake',
            ' FAULT!' if self.fault else ''), end='', flush=True)

    def toggle_coast(self):
        self.coast = not self.coast
        b = Bool(); b.data = self.coast
        self.coast_pub.publish(b)
        self.set()

def main():
    rclpy.init()
    node = Teleop()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print(HELP % ('brake', SPEEDS[0], node.r))
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setraw(fd)
    try:
        while True:
            r, _, _ = select.select([fd], [], [], 0.1)
            if not r:
                continue
            for c in os.read(fd, 32):
                s = SPEEDS[node.si]
                if c == 3: raise KeyboardInterrupt
                elif c == ord('w'): node.set(vx=s, vy=0.0, wz=0.0)
                elif c == ord('s'): node.set(vx=-s, vy=0.0, wz=0.0)
                elif c == ord('a'): node.set(vy=s, vx=0.0, wz=0.0)
                elif c == ord('d'): node.set(vy=-s, vx=0.0, wz=0.0)
                elif c == ord('q'): node.set(wz=node.r, vx=0.0, vy=0.0)
                elif c == ord('e'): node.set(wz=-node.r, vx=0.0, vy=0.0)
                elif c == ord(' '): node.set(vx=0.0, vy=0.0, wz=0.0)
                elif c == ord('j'): node.toggle_coast()
                elif c == ord('r'):
                    b = Bool(); b.data = True
                    node.clear_pub.publish(b)
                    print('\n已发 fault_clear=true（障碍仍在会重新锁存）')
                elif c == ord('f'):
                    node.si = (node.si + 1) % len(SPEEDS)
                    node.set()
                elif c == ord(','): node.r = max(0.2, round(node.r - 0.2, 2)); node.set()
                elif c == ord('.'): node.r = min(2.0, round(node.r + 0.2, 2)); node.set()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node.set(vx=0.0, vy=0.0, wz=0.0)
        time.sleep(0.3)
        node.destroy_node()
        rclpy.shutdown()
        print('\n已发零速退出')

if __name__ == '__main__':
    main()
