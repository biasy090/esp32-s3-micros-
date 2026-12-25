import math
import time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def main():
    rclpy.init()
    node = rclpy.create_node('spin_check')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    state = {'yaw': None, 'wz': 0.0}

    def cb(msg):
        q = msg.pose.pose.orientation
        state['yaw'] = math.degrees(2.0 * math.atan2(q.z, q.w))
        state['wz'] = msg.twist.twist.angular.z

    node.create_subscription(Odometry, '/odom', cb, 10)

    # 等 /odom 出第一帧（同时确认订阅链路已通）
    t0 = time.time()
    while time.time() - t0 < 8.0 and state['yaw'] is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    if state['yaw'] is None:
        print('ERROR: /odom 8s 内没收到')
        rclpy.shutdown()
        return
    print('linked, yaw = %.2f deg' % state['yaw'])

    # 等 DDS 发现完成（micro-ROS 侧 cmd_vel 订阅匹配需要一点时间）
    time.sleep(2.0)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.02)

    y0 = state['yaw']
    print('yaw before: %.2f deg' % y0)

    # 原地左转：wz=+0.3 rad/s 约 1.0s → 理论 ~17°
    t0 = time.time()
    n = 0
    while time.time() - t0 < 1.0:
        tw = Twist()
        tw.angular.z = 0.3
        pub.publish(tw)
        n += 1
        rclpy.spin_once(node, timeout_sec=0.02)
        time.sleep(0.04)

    # 停车
    for _ in range(10):
        pub.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.02)
        time.sleep(0.05)

    end = time.time() + 1.5
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    y1 = state['yaw']
    print('published %d twist, odom wz during: %.2f rad/s' % (n, state['wz']))
    print('yaw after : %.2f deg' % y1)
    print('delta     : %+.2f deg (左转应为正)' % (y1 - y0))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()