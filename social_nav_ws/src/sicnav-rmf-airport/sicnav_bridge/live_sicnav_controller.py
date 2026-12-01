#!/usr/bin/env python3
"""
10 Hz closed-loop client: /sicnav/jmid_predictions -> SICNav/Acados server.

Pipeline (each stage runs in its own process, so stages overlap):

  Gazebo state_reader (10 Hz frames)
      -> live_jmid_bridge  (JMID request per frame, 0.25 s history)
      -> this node         (one SICNav solve per fresh prediction)
      -> [v, omega]

Rules kept from send_live_sicnav_once.py:
  * robot_t0 / humans_t0 come from the SAME snapshot that produced the
    JMID prediction. No newer ROS state is mixed in.

Rate handling:
  * Only the newest prediction packet is kept. If a solve is still running
    when new packets arrive, older ones are dropped (no backlog).
  * Stats are printed every 2 s and published on /sicnav/controller_status.

Command output:
  * Disabled by default (README: until solver stability is validated).
  * --publish-cmd publishes geometry_msgs/Twist on /cmd_vel_unstamped and
    sends zero velocity if no fresh command arrives within --cmd-timeout.
"""

import argparse
import json
import math
import socket
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist


SOCKET_PATH = "/tmp/sicnav_acados.sock"

GOAL = {
    "x": 141.0,
    "y": -41.7,
}

CONTROL_RATE = 10.0
STATS_PERIOD = 2.0


class LiveSICNavController(Node):

    def __init__(self, args):
        super().__init__("live_sicnav_controller")

        self.args = args
        self.goal = {"x": args.goal_x, "y": args.goal_y}
        self.waypoints = None   # set from the first packet (start position)
        self.wp_idx = 0
        self.finished = False

        self.lock = threading.Lock()
        self.cv = threading.Condition(self.lock)
        self.latest_packet = None
        self.last_solved_seq = None
        self.running = True

        self.last_cmd = None
        self.last_cmd_wall = 0.0

        self.stats = self.new_stats()
        self.stats_wall_start = time.time()

        self.create_subscription(
            String,
            "/sicnav/jmid_predictions",
            self.pred_cb,
            10,
        )

        self.result_pub = self.create_publisher(
            String, "/sicnav/controller_cmd", 10
        )
        self.status_pub = self.create_publisher(
            String, "/sicnav/controller_status", 10
        )

        self.cmd_pub = None
        if args.publish_cmd:
            self.cmd_pub = self.create_publisher(
                Twist, args.cmd_topic, 10
            )
            # watchdog runs at control rate
            self.create_timer(1.0 / CONTROL_RATE, self.watchdog_cb)

        self.create_timer(0.1, self.print_stats)

        self.solver_thread = threading.Thread(
            target=self.solver_loop, daemon=True
        )
        self.solver_thread.start()

        print()
        print("====================================")
        print("LIVE SICNAV CONTROLLER (10 Hz loop)")
        print("====================================")
        print("socket      :", SOCKET_PATH)
        print("goal        :", self.goal)
        print(
            "cmd publish :",
            f"ENABLED -> {args.cmd_topic}" if args.publish_cmd else "DISABLED",
        )
        print()


    @staticmethod
    def new_stats():
        return {
            "packets": 0,
            "dropped": 0,
            "solves": 0,
            "failed": 0,
            "solve_ms_sum": 0.0,
            "solve_ms_max": 0.0,
            "roundtrip_ms_sum": 0.0,
            "e2e_ms_sum": 0.0,
            "e2e_ms_max": 0.0,
        }


    # ------------------------------------------------------
    # Prediction input
    # ------------------------------------------------------

    def pred_cb(self, msg):

        try:
            packet = json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f"prediction JSON error: {e}")
            return

        missing = [
            k for k in
            ("forecast", "log_prob", "rmf_ids", "robot_t0", "humans_t0")
            if k not in packet
        ]
        if missing:
            self.get_logger().error(f"JMID packet missing fields: {missing}")
            return

        if len(packet["humans_t0"]) != 3:
            self.get_logger().error(
                f"Expected 3 synchronized humans, got {len(packet['humans_t0'])}"
            )
            return

        with self.cv:
            self.stats["packets"] += 1
            if self.latest_packet is not None:
                self.stats["dropped"] += 1   # overwritten before solving
            self.latest_packet = packet
            self.cv.notify()


    # ------------------------------------------------------
    # Solver loop (separate thread, newest packet only)
    # ------------------------------------------------------

    def solver_loop(self):

        while self.running:

            with self.cv:
                while self.running and self.latest_packet is None:
                    self.cv.wait(timeout=0.5)
                if not self.running:
                    return
                packet = self.latest_packet
                self.latest_packet = None

            # Scenario start gate: hold the robot until the humans start.
            start_t = self.args.start_sim_time
            if start_t is not None and float(packet.get("sim_time_t0", 0.0)) < start_t:
                if self.cmd_pub is not None:
                    self.publish_twist(0.0, 0.0)
                if not getattr(self, "_gate_msg", False):
                    self.get_logger().info(
                        f"holding robot until sim time {start_t:.1f} s (humans start)")
                    self._gate_msg = True
                continue
            if start_t is not None and not getattr(self, "_gate_open", False):
                self.get_logger().info("start gate open: robot released")
                self._gate_open = True

            # Waypoints: goal, then (with --return-to-start) back to where the
            # robot started. Switch when within --goal-tol of the current one.
            rx = float(packet["robot_t0"]["x"])
            ry = float(packet["robot_t0"]["y"])
            if self.waypoints is None and self.args.waypoints:
                # --waypoints "x,y;x,y;...": drive them in order, --laps times
                wps = [dict(zip(("x", "y"), map(float, w.split(","))))
                       for w in self.args.waypoints.split(";") if w.strip()]
                self.waypoints = wps * max(1, self.args.laps)
                self.wp_idx = 0
                self.goal = dict(self.waypoints[0])
                self.get_logger().info(
                    f"route: {len(wps)} waypoints x {max(1, self.args.laps)} laps: "
                    + " -> ".join(f"({w['x']:.2f},{w['y']:.2f})" for w in wps))
            if self.waypoints is None:
                self.waypoints = [dict(self.goal)]
                if self.args.return_to_start:
                    self.waypoints.append({"x": rx, "y": ry})
                    # --laps N: goal -> start repeated N times
                    for _ in range(max(1, self.args.laps) - 1):
                        self.waypoints += [dict(self.goal), {"x": rx, "y": ry}]
                self.wp_idx = 0
                self.get_logger().info(
                    "route: " + " -> ".join(f"({w['x']:.2f},{w['y']:.2f})" for w in self.waypoints))
            if self.args.waypoints and self.args.lookahead > 0:
                self.follow_path(rx, ry)
            wp = self.waypoints[self.wp_idx]
            if self.args.waypoints and self.args.lookahead > 0:
                pass   # progress / finish handled by follow_path()
            elif math.hypot(wp["x"] - rx, wp["y"] - ry) < self.args.goal_tol:
                if self.wp_idx + 1 < len(self.waypoints):
                    self.wp_idx += 1
                    self.goal = dict(self.waypoints[self.wp_idx])
                    self.get_logger().info(
                        f"reached ({wp['x']:.2f},{wp['y']:.2f}) -> next goal "
                        f"({self.goal['x']:.2f},{self.goal['y']:.2f})")
                elif not self.finished:
                    self.finished = True
                    self.get_logger().info(
                        f"route finished at ({wp['x']:.2f},{wp['y']:.2f}); holding position")
            if self.finished:
                if self.cmd_pub is not None:
                    self.publish_twist(0.0, 0.0)
                continue

            request = {
                "cmd": "solve",
                # SAME state that generated this JMID prediction
                "robot": packet["robot_t0"],
                "humans": packet["humans_t0"],
                "prediction": packet,
                "goal": self.goal,
            }

            start = time.perf_counter()

            try:
                result = self.call_server(request)
            except Exception as e:
                result = {"ok": False, "error": repr(e)}

            roundtrip_ms = (time.perf_counter() - start) * 1000.0
            now = time.time()
            e2e_ms = (now - float(packet.get("capture_wall_time", now))) * 1000.0

            with self.lock:
                st = self.stats
                if result.get("ok", False):
                    st["solves"] += 1
                    st["solve_ms_sum"] += float(result.get("solve_ms", 0.0))
                    st["solve_ms_max"] = max(
                        st["solve_ms_max"], float(result.get("solve_ms", 0.0))
                    )
                    st["roundtrip_ms_sum"] += roundtrip_ms
                    st["e2e_ms_sum"] += e2e_ms
                    st["e2e_ms_max"] = max(st["e2e_ms_max"], e2e_ms)
                else:
                    st["failed"] += 1

            if not result.get("ok", False):
                self.get_logger().error(
                    f"SICNav solve failed: {result.get('error', 'unknown')}"
                )
                continue

            out = dict(result)
            out.update(
                {
                    "seq": packet.get("seq"),
                    "jmid_request_id": packet.get("request_id"),
                    "sim_time_t0": packet.get("sim_time_t0"),
                    "roundtrip_ms": round(roundtrip_ms, 3),
                    "e2e_ms": round(e2e_ms, 3),
                }
            )

            msg = String()
            msg.data = json.dumps(out, separators=(",", ":"))
            self.result_pub.publish(msg)

            with self.lock:
                self.last_cmd = (float(result["v"]), float(result["omega"]))
                self.last_cmd_wall = now

            if self.cmd_pub is not None:
                self.publish_twist(*self.last_cmd)


    def follow_path(self, rx, ry):
        """--lookahead L (with --waypoints): treat start + waypoints as one
        polyline, track progress by projecting the robot onto it (forward only,
        searching the current and next two segments, so the robot does not have
        to touch every waypoint and never turns back after a detour, and a
        self-crossing path such as an 8 is not short-cut), and give the MPC the
        point L m further along the path as its goal."""
        if getattr(self, "path", None) is None:
            self.path = [(rx, ry)] + [(w["x"], w["y"]) for w in self.waypoints]
            self.seg = 0
            self.lap_len = len(self.waypoints) // max(1, self.args.laps)
            self.laps_done = 0
        P = self.path
        best = None
        for s in range(self.seg, min(self.seg + 3, len(P) - 1)):
            (ax, ay), (bx, by) = P[s], P[s + 1]
            vx, vy = bx - ax, by - ay
            ll = vx * vx + vy * vy
            u = 0.0 if ll < 1e-12 else max(0.0, min(1.0, ((rx - ax) * vx + (ry - ay) * vy) / ll))
            d = math.hypot(ax + u * vx - rx, ay + u * vy - ry)
            if best is None or d < best[0] - 1e-6:
                best = (d, s, u)
        _, s, u = best
        self.seg = s
        laps = (s + (1 if u >= 1.0 else 0)) // max(1, self.lap_len)
        if laps > self.laps_done and not self.finished:
            self.laps_done = laps
            self.get_logger().info(f"lap {laps} done")
        fx, fy = P[-1]
        if s == len(P) - 2 and (u >= 1.0 or math.hypot(fx - rx, fy - ry) < self.args.goal_tol):
            if not self.finished:
                self.finished = True
                if self.laps_done < max(1, self.args.laps):
                    self.get_logger().info(f"lap {max(1, self.args.laps)} done")
                self.get_logger().info(f"route finished at ({fx:.2f},{fy:.2f}); holding position")
            return
        # carrot: walk `lookahead` m along the path from the projection
        (ax, ay), (bx, by) = P[s], P[s + 1]
        px, py = ax + u * (bx - ax), ay + u * (by - ay)
        rem, k = self.args.lookahead, s
        while True:
            nx, ny = P[k + 1]
            seg = math.hypot(nx - px, ny - py)
            if rem <= seg or k + 1 >= len(P) - 1:
                f = 1.0 if seg < 1e-9 else min(1.0, rem / seg)
                self.goal = {"x": px + f * (nx - px), "y": py + f * (ny - py)}
                return
            rem -= seg
            k += 1
            px, py = nx, ny

    def call_server(self, request):

        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self.args.solve_timeout)

        try:
            sock.connect(SOCKET_PATH)
            sock.sendall(
                (json.dumps(request, separators=(",", ":")) + "\n").encode()
            )

            data = b""
            while b"\n" not in data:
                chunk = sock.recv(65536)
                if not chunk:
                    break
                data += chunk
        finally:
            sock.close()

        if not data:
            raise RuntimeError("empty response from SICNav server")

        return json.loads(data.split(b"\n", 1)[0].decode())


    # ------------------------------------------------------
    # Command output
    # ------------------------------------------------------

    def publish_twist(self, v, omega):
        twist = Twist()
        twist.linear.x = float(v)
        twist.angular.z = float(omega)
        self.cmd_pub.publish(twist)


    def watchdog_cb(self):
        with self.lock:
            age = time.time() - self.last_cmd_wall
            has_cmd = self.last_cmd is not None
        if has_cmd and age > self.args.cmd_timeout:
            self.publish_twist(0.0, 0.0)


    # ------------------------------------------------------
    # Stats
    # ------------------------------------------------------

    def print_stats(self):

        now = time.time()
        elapsed = now - self.stats_wall_start
        if elapsed < STATS_PERIOD:
            return

        with self.lock:
            st = self.stats
            self.stats = self.new_stats()
            self.stats_wall_start = now

        n = st["solves"]

        def mean(key):
            return st[key] / n if n else float("nan")

        print(
            f"[ctrl] pred in {st['packets'] / elapsed:5.1f} Hz | "
            f"solve {n / elapsed:5.1f} Hz | "
            f"solve_ms mean {mean('solve_ms_sum'):6.1f} / max {st['solve_ms_max']:6.1f} | "
            f"e2e mean {mean('e2e_ms_sum'):6.1f} / max {st['e2e_ms_max']:6.1f} ms | "
            f"dropped {st['dropped']} failed {st['failed']}"
        )

        msg = String()
        msg.data = json.dumps(
            {
                "pred_hz": st["packets"] / elapsed,
                "solve_hz": n / elapsed,
                "solve_ms_mean": mean("solve_ms_sum") if n else None,
                "solve_ms_max": st["solve_ms_max"],
                "roundtrip_ms_mean": mean("roundtrip_ms_sum") if n else None,
                "e2e_ms_mean": mean("e2e_ms_sum") if n else None,
                "e2e_ms_max": st["e2e_ms_max"],
                "dropped": st["dropped"],
                "failed": st["failed"],
            }
        )
        self.status_pub.publish(msg)


def main():

    parser = argparse.ArgumentParser()
    parser.add_argument("--goal-x", type=float, default=GOAL["x"])
    parser.add_argument("--goal-y", type=float, default=GOAL["y"])
    parser.add_argument(
        "--publish-cmd", action="store_true",
        help="publish Twist to --cmd-topic (default: disabled)",
    )
    parser.add_argument("--cmd-topic", default="/cmd_vel_unstamped")
    parser.add_argument(
        "--cmd-timeout", type=float, default=0.5,
        help="send zero velocity if no fresh command within this many seconds",
    )
    parser.add_argument("--solve-timeout", type=float, default=5.0)
    parser.add_argument(
        "--return-to-start", action="store_true",
        help="after reaching the goal, drive back to the start position and stop",
    )
    parser.add_argument("--waypoints", default=None,
                        help='"x,y;x,y;..." route driven in order (replaces goal / return-to-start)')
    parser.add_argument("--lookahead", type=float, default=0.0,
                        help="with --waypoints: follow them as a path, goal = point this far ahead (m)")
    parser.add_argument("--laps", type=int, default=1,
                        help="with --return-to-start: drive goal -> start this many times")
    parser.add_argument("--goal-tol", type=float, default=0.3,
                        help="distance (m) at which a waypoint counts as reached")
    parser.add_argument(
        "--start-sim-time", type=float, default=None,
        help="do not move the robot before this Gazebo sim time (scenario start)",
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = LiveSICNavController(args)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        with node.cv:
            node.cv.notify_all()
        if node.cmd_pub is not None and rclpy.ok():
            node.publish_twist(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
