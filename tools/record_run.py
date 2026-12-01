#!/usr/bin/env python3
"""
/sicnav/state_frame 을 기록 (로봇 + 전체 보행자, 10 Hz).

  python3 tools/record_run.py OUT.json --goal 150.2 -39.1 [--timeout 90]

로봇이 목표 0.3 m 안에 2초 머물거나 timeout 이면 종료.
분석: python3 tools/analyze_run.py OUT.json
"""

import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--goal", nargs=2, type=float, required=True)
    ap.add_argument("--timeout", type=float, default=90.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("record_run")
    frames = []
    state = {"at_goal_since": None, "done": False, "moved": False}
    start_xy = []

    def cb(msg):
        f = json.loads(msg.data)
        frames.append(f)
        r = f["robot"]
        if not start_xy:
            start_xy.append((r["x"], r["y"]))
        if math.hypot(r["x"] - start_xy[0][0], r["y"] - start_xy[0][1]) > 0.3:
            state["moved"] = True
        d = math.hypot(args.goal[0] - r["x"], args.goal[1] - r["y"])
        if state["moved"] and d < 0.3:
            if state["at_goal_since"] is None:
                state["at_goal_since"] = f["sim_time"]
            elif f["sim_time"] - state["at_goal_since"] > 2.0:
                state["done"] = True
        else:
            state["at_goal_since"] = None

    node.create_subscription(String, "/sicnav/state_frame", cb, 50)
    t0 = time.time()
    try:
        while not state["done"] and time.time() - t0 < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:   # Ctrl+C / SIGINT: still save what was recorded
        pass

    json.dump({"goal": args.goal, "reached": state["done"], "frames": frames},
              open(args.out, "w"))
    print(f"[record_run] {len(frames)} frames, reached={state['done']} -> {args.out}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
