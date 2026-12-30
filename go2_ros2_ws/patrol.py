"""预览路线用 python patrol.py，实际导航加 --send。"""
import argparse
import csv
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
import yaml

from nav_goal import make_goal, send_goal

ROOT = Path(__file__).resolve().parent


def run_patrol(node, client, points, timeout, record):
    for point in points:
        print("前往", point["name"], flush=True)
        goal = make_goal(node, point["x"], point["y"], point["yaw_deg"])
        start = time.monotonic()
        ok = send_goal(node, client, goal, timeout)
        record(point, ok, time.monotonic() - start)
        if not ok:
            return False
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--send", action="store_true")
    args = parser.parse_args()
    cfg = yaml.safe_load((ROOT / "patrol.yaml").read_text(encoding="utf-8"))
    points = cfg["points"]
    timeout = float(cfg["timeout_s"])
    if not points or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("检查巡检点和单点超时")
    for point in points:
        for key in ("x", "y", "yaw_deg"):
            point[key] = float(point[key])
            if not math.isfinite(point[key]):
                raise ValueError(key)
        print(point["name"], point["x"], point["y"], point["yaw_deg"])
    if not args.send:
        print("仅预览，未发送目标")
        return

    rclpy.init()
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = rclpy.create_node("go2_patrol")
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    try:
        if not client.wait_for_server(timeout_sec=8.0):
            raise SystemExit("导航服务端未就绪")
        path = ROOT / "reports" / f"patrol_{time.time_ns()}.csv"
        path.parent.mkdir(exist_ok=True)
        print("报告", path, flush=True)
        with path.open("x", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow(["name", "x", "y", "yaw_deg", "success", "elapsed_s"])

            def record(p, ok, elapsed):
                writer.writerow([p["name"], p["x"], p["y"], p["yaw_deg"], ok, round(elapsed, 2)])
                f.flush()

            if not run_patrol(node, client, points, timeout, record):
                raise SystemExit("当前目标未成功，停止派发后续目标")
            print("全部巡检点已到达")
    except KeyboardInterrupt:
        raise SystemExit("巡检已中断")
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
