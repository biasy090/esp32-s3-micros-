import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from car_host.action import RunMission


def spin_until(node, future, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if future.done():
            return True
    return future.done()


def main():
    rclpy.init()
    node = Node("m2_cancel_test")
    client = ActionClient(node, RunMission, "run_mission")
    if not client.wait_for_server(timeout_sec=5.0):
        print("NO_SERVER")
        return 1
    goal = RunMission.Goal()
    goal.repeats = 1
    goal.dist_m = 0.5
    goal.scale = 1.0
    send_future = client.send_goal_async(goal)
    if not spin_until(node, send_future, 5.0):
        print("SEND_TIMEOUT")
        return 1
    gh = send_future.result()
    if gh is None or not gh.accepted:
        print("REJECTED")
        return 1
    print("ACCEPTED; running 2.5s then cancel...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.5:
        rclpy.spin_once(node, timeout_sec=0.05)
    cancel_future = gh.cancel_goal_async()
    if not spin_until(node, cancel_future, 5.0):
        print("CANCEL_TIMEOUT")
        return 1
    resp = cancel_future.result()
    print("CANCEL_RESPONSE goals_canceling=%d" % len(resp.goals_canceling))
    res_future = client.async_get_result(gh)
    if not spin_until(node, res_future, 10.0):
        print("RESULT_TIMEOUT")
        return 1
    wrapped = res_future.result()
    print("RESULT_STATUS=%d" % wrapped.status)
    if wrapped.result is not None:
        print("RESULT_SUCCESS=%s" % wrapped.result.success)
        print(wrapped.result.summary)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())