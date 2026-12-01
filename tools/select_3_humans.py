#!/usr/bin/env python3
"""
/sicnav/state_frame (모든 보행자) -> /sicnav/state_frame_3 (보행자 3명)

SICNav/JMID 파이프라인은 보행자 3명 고정. 이 PC 공항 월드에는 10명이 있어서,
처음 프레임에서 로봇과 가장 가까운 3명을 골라 그 ID를 계속 유지함
(ID가 바뀌면 브리지가 JMID 히스토리를 초기화하므로 매 프레임 다시 고르지 않음).

임시 어댑터: 팀원 월드처럼 군중 자체를 3명으로 맞추면 필요 없음.
"""

import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Select3(Node):

    def __init__(self):
        super().__init__("select_3_humans")
        self.ids = None
        self.pub = self.create_publisher(String, "/sicnav/state_frame_3", 10)
        self.create_subscription(String, "/sicnav/state_frame", self.cb, 10)

    def cb(self, msg):
        frame = json.loads(msg.data)
        humans = frame["humans"]
        robot = frame["robot"]

        by_id = {h["id"]: h for h in humans}

        if self.ids is None or not all(i in by_id for i in self.ids):
            nearest = sorted(
                humans,
                key=lambda h: math.hypot(h["x"] - robot["x"], h["y"] - robot["y"]),
            )[:3]
            self.ids = sorted(h["id"] for h in nearest)
            self.get_logger().info(f"tracking humans (nearest 3 at start): {self.ids}")

        frame["humans"] = [by_id[i] for i in self.ids]
        out = String()
        out.data = json.dumps(frame, separators=(",", ":"))
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Select3()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
