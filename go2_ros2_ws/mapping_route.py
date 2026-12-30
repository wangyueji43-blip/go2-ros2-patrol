"""仅用于 go2_indoor.mjb 仿真。按预设路线补图，不做动态避障。"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


# odom 坐标，单位米。从出生点向北，沿外围顺时针一圈，再进入中间通道。
ROUTE = [(0, 2.9), (8.9, 2.9), (8.9, 0), (7.6, 0),
         (7.6, -2.95), (0, -2.95), (0, 0), (5.5, 0)]


def command(pose, goal):
    p, q = pose.position, pose.orientation
    dx, dy = goal[0] - p.x, goal[1] - p.y
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    # R 的转置将 odom 下的位置误差转换到机身坐标系。
    ex = c * dx + s * dy
    ey = -s * dx + c * dy
    msg = Twist()
    msg.linear.x = max(-0.45, min(0.75, 1.2 * ex))#P控制，距离目标越近，指令速度越小
    msg.linear.y = max(-0.42, min(0.42, 1.2 * ey))
    msg.angular.z = max(-0.8, min(0.8, -1.5 * yaw))
    return msg, math.hypot(dx, dy)


def main():
    rclpy.init()
    node = rclpy.create_node("go2_mapping_route")
    pub = node.create_publisher(Twist, "/cmd_vel", 1)
    latest = None

    def on_odom(msg):
        nonlocal latest
        latest = msg.pose.pose

    node.create_subscription(Odometry, "/odom", on_odom, 1)
    started = False
    try:
        for i, goal in enumerate(ROUTE, 1):
            deadline = time.monotonic() + 40
            while time.monotonic() < deadline:
                latest = None
                rclpy.spin_once(node, timeout_sec=0.5 if started else 5.0)
                if latest is None:
                    raise SystemExit("未收到里程计，停止运行")
                p = latest.position
                if not started:
                    if math.hypot(p.x, p.y) > 0.4 or node.count_publishers("/cmd_vel") > 1:
                        raise SystemExit("请从出生点启动，并关闭其他速度发布节点")
                    started = True
                msg, distance = command(latest, goal)
                if distance < 0.22:
                    print(f"{i}/{len(ROUTE)} 到达 {goal}，实际 ({p.x:.2f}, {p.y:.2f})", flush=True)
                    break
                pub.publish(msg)
            else:
                raise SystemExit(f"前往 {goal} 超时，位置 ({p.x:.2f}, {p.y:.2f})")
    finally:
        if rclpy.ok():
            if started:
                pub.publish(Twist())
            rclpy.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
