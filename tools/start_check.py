import sys
import time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def main():
    vcmd = float(sys.argv[1]) if len(sys.argv) > 1 else 0.20
    rclpy.init()
    node = rclpy.create_node('start_check')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    samples = []  # (t, vx, x)

    def cb(msg):
        samples.append((time.monotonic(), msg.twist.twist.linear.x,
                        msg.pose.pose.position.x))

    node.create_subscription(Odometry, '/odom', cb, 10)

    # 等 odom 连通
    t0 = time.monotonic()
    while time.monotonic() - t0 < 6.0 and not samples:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not samples:
        print('ERROR: no /odom')
        rclpy.shutdown()
        return
    time.sleep(1.5)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.02)

    samples.clear()
    t0 = time.monotonic()
    last = 0.0
    while time.monotonic() - t0 < 1.0:
        now = time.monotonic()
        if now - last >= 0.05:
            tw = Twist(); tw.linear.x = vcmd
            pub.publish(tw); last = now
        rclpy.spin_once(node, timeout_sec=0.01)

    # 停车
    t_pub_end = time.monotonic()
    while time.monotonic() - t0 < 1.8:
        now = time.monotonic()
        if now - last >= 0.05:
            pub.publish(Twist()); last = now
        rclpy.spin_once(node, timeout_sec=0.01)

    # 输出：t 从开始发指令算起
    vmax = max(s[1] for s in samples) if samples else 0.0
    print('samples=%d  vx_max=%.3f m/s (cmd 0.20)' % (len(samples), vmax))
    for s in samples:
        if s[0] - t0 <= 1.0 or s[0] > t_pub_end - t0:
            print('t=%.2f  vx=%+.3f  x=%+.3f' % (s[0] - t0, s[1], s[2]))
    if samples:
        print('final x=%.3f m' % samples[-1][2])
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()