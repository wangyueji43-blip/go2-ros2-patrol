"""只读记录 map 下的位姿、最近的速度指令与里程计角速度，输出 CSV。"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node("go2_nav_trace")
    buf = Buffer()
    listener = TransformListener(buf, node)
    cmds = {}
    print("time,x,y,yaw_deg,cmd_wz,odom_wz,cmd_age_s,odom_x,odom_y,odom_yaw,"
          "nav_vx,nav_vy,nav_age,smooth_vx,smooth_vy,smooth_age,cmd_vx,cmd_vy", flush=True)

    def on_cmd(msg, key):
        cmds[key] = (msg, time.monotonic())

    def on_odom(msg):
        try:
            tf = buf.lookup_transform("map", "base_link", rclpy.time.Time())
        except TransformException:
            return
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        now = time.monotonic()
        def velocity(key):
            if key not in cmds:
                return (math.nan,) * 4
            v, stamp = cmds[key]
            return v.linear.x, v.linear.y, v.angular.z, now - stamp
        vx, vy, wz, age = velocity("cmd_vel")
        nx, ny, _, na = velocity("cmd_vel_nav")
        sx, sy, _, sa = velocity("cmd_vel_smoothed")
        pos, rot = msg.pose.pose.position, msg.pose.pose.orientation
        heading = math.atan2(2*(rot.w*rot.z+rot.x*rot.y), 1-2*(rot.y**2+rot.z**2))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        print(f"{t:.3f},{p.x:.4f},{p.y:.4f},{math.degrees(yaw):.2f},"
              f"{wz:.4f},{msg.twist.twist.angular.z:.4f},{age:.3f},"
              f"{pos.x},{pos.y},{heading},{nx},{ny},{na},{sx},{sy},{sa},{vx},{vy}", flush=True)

    for topic in ("cmd_vel_nav", "cmd_vel_smoothed", "cmd_vel"):
        node.create_subscription(Twist, "/" + topic, lambda msg, k=topic: on_cmd(msg, k), 10)
    node.create_subscription(Odometry, "/odom", on_odom, 10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
