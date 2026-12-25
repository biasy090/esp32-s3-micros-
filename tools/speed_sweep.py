import time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def main():
    rclpy.init()
    node = rclpy.create_node('speed_sweep')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    samples = []

    def cb(msg):
        samples.append((time.monotonic(), msg.twist.twist.linear.x))

    node.create_subscription(Odometry, '/odom', cb, 10)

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

    def drive(vx, dur, settle=0.5):
        seg = []
        last = 0.0
        t0 = time.monotonic()
        while time.monotonic() - t0 < dur + settle:
            now = time.monotonic()
            if now - last >= 0.05:
                tw = Twist()
                tw.linear.x = vx if now - t0 < dur else 0.0
                pub.publish(tw)
                last = now
            rclpy.spin_once(node, timeout_sec=0.01)
            if samples and dur * 0.5 <= time.monotonic() - t0 < dur:
                seg.append(samples[-1][1])
        return seg

    print('%6s %8s %8s %8s %8s' % ('cmd', 'mean', 'min', 'max', 'p2p/mean'))
    # 正反成对，位置基本回到原地，避免越跑越远
    for spd in (0.20, 0.40, 0.60):
        for sgn in (+1.0, -1.0):
            seg = drive(sgn * spd, 0.7)
            if not seg:
                print('no samples')
                continue
            m = sum(seg) / len(seg)
            mn, mx = min(seg), max(seg)
            # 用绝对值统计（反跑速度为负）
            am = abs(m)
            print('%+6.2f %8.3f %8.3f %8.3f %7.0f%%' % (
                sgn * spd, m, mn, mx, 100.0 * (mx - mn) / am if am > 1e-6 else 0))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()