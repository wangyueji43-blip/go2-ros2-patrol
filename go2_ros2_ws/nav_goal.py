import argparse
import math
import select
import signal
import sys
import time
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

def make_goal(node, x, y, yaw_deg):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    pose = goal.pose.pose
    pose.position.x = x
    pose.position.y = y
    yaw = math.radians(yaw_deg)
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)
    return goal

def on_feedback(msg):
    now = time.monotonic()
    if now - getattr(on_feedback, 'last', -math.inf) < 0.5:
        return
    if sys.stdout.isatty() and (not select.select([], [sys.stdout], [], 0)[1]):
        return
    on_feedback.last = now
    f = msg.feedback
    print(f'剩余路径 {f.distance_remaining:.2f} m，恢复次数 {f.number_of_recoveries}', end='\r', flush=True)

def send_goal(node, client, goal, timeout=90.0):
    future = client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, future)
    goal_handle = future.result()
    if not goal_handle.accepted:
        print('导航目标被拒绝')
        return False
    response = None
    try:
        result_future = goal_handle.get_result_async()
        start = time.monotonic()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=timeout)
        if not result_future.done():
            print(f'\n等待超过 {timeout:g} 秒')
            return False
        response = result_future.result()
    finally:
        if response is None and rclpy.ok():
            print('\n请求取消当前目标')
            cancel = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=3.0)
            end = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(node, end, timeout_sec=4.0)
            if end.done() and end.result().status == GoalStatus.STATUS_CANCELED:
                print('服务端已确认取消')
            else:
                print('未确认取消，请检查 Nav2 任务状态')
    print(f'\n导航任务结束，耗时 {time.monotonic() - start:.2f} 秒')
    print('任务状态', response.status)
    print('错误码', response.result.error_code)
    print('错误信息', response.result.error_msg)
    return response.status == GoalStatus.STATUS_SUCCEEDED and response.result.error_code == 0

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--send', action='store_true')
    parser.add_argument('--x', type=float, default=2.5)
    parser.add_argument('--y', type=float, default=2.9)
    parser.add_argument('--yaw', type=float, default=0.0, help='目标航向角，单位度')
    parser.add_argument('--timeout', type=float, default=90.0, help='接受目标后的等待秒数')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout 必须是有限正数')
    rclpy.init()
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = rclpy.create_node('go2_goal_client')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            raise SystemExit('未找到 /navigate_to_pose，请检查 Nav2 是否启动')
        goal = make_goal(node, args.x, args.y, args.yaw)
        print(f'找到导航服务端，目标 map ({args.x}, {args.y})，航向 {args.yaw}°')
        if args.send:
            if not send_goal(node, client, goal, args.timeout):
                raise SystemExit('未成功到达目标')
        else:
            print('仅检查连接，未发送目标')
    except KeyboardInterrupt:
        raise SystemExit('客户端已中断')
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == '__main__':
    main()
