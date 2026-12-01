#!/usr/bin/env python3

import json
import math
import socket
import os
import time
import threading
import queue
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


SOCKET_PATH = "/tmp/sicnav_jmid.sock"

# JMID was trained on 0.25 s history spacing -> keep it.
DT = 0.25
NUM_FRAMES = 6
EXPECTED_HUMANS = 3

# Gazebo state frames arrive at 10 Hz (paper real-time controller rate).
# Every incoming frame triggers one JMID request (if the worker is idle),
# so predictions are refreshed at up to 10 Hz while the JMID input
# history keeps its 0.25 s spacing (interpolated from the 10 Hz buffer).
FRAME_RATE = 10.0
HISTORY_SPAN = DT * (NUM_FRAMES - 1)          # 1.25 s
RAW_BUFFER_SPAN = HISTORY_SPAN + 0.5          # keep a bit extra
TIME_TOL = 1e-6

# SICNAV_DYNAMIC_HUMANS=1: the world may have more than 3 humans (read the full
# /sicnav/state_frame). Keep the history of every human and give JMID / SICNav
# the 3 closest to the robot, re-chosen on every request (a newcomer replaces
# the farthest member only if it is DYN_HYST m closer, to avoid flip-flopping).
# History is kept for everyone, so a switch does not reset it. All humans also
# travel with the packet ("humans_all_t0") for layers that can use them.
DYNAMIC_HUMANS = os.environ.get("SICNAV_DYNAMIC_HUMANS", "0") == "1"
DYN_HYST = 0.5
STATS_PERIOD = 2.0


class LiveJMIDBridge(Node):

    def __init__(self):
        super().__init__("live_jmid_bridge")

        # --------------------------------------------------
        # Latest Gazebo/RMF states
        # --------------------------------------------------
        self.latest_humans = None
        self.latest_robot = None
        self.latest_sim_time = None

        self.rmf_ids = None
        self.id_mapping = None

        # rolling raw 10 Hz frames (sim-time ordered)
        self.raw = deque()

        # rate statistics (sim time + wall time)
        self.stats = {
            "frames": 0,
            "requests": 0,
            "skipped_busy": 0,
            "results": 0,
            "latency_sum": 0.0,
            "latency_max": 0.0,
        }
        self.stats_wall_start = time.time()
        self.request_seq = 0

        self.state_lock = threading.Lock()

        # --------------------------------------------------
        # Async JMID inference
        # --------------------------------------------------
        self.infer_pool = ThreadPoolExecutor(max_workers=1)
        self.inference_running = False

        self.result_queue = queue.Queue()

        # --------------------------------------------------
        # ROS subscribers
        # --------------------------------------------------
        self.create_subscription(
            String,
            "/sicnav/state_frame",
            self.frame_cb,
            10
        )

        # --------------------------------------------------
        # ROS publishers
        # --------------------------------------------------
        self.pred_pub = self.create_publisher(
            String,
            "/sicnav/jmid_predictions",
            10
        )

        self.status_pub = self.create_publisher(
            String,
            "/sicnav/jmid_status",
            10
        )

        # publish finished async results
        self.create_timer(
            0.05,
            self.result_timer_cb
        )

        print()
        print("==============================")
        print("LIVE JMID BRIDGE")
        print("==============================")
        print(f"history frames : {NUM_FRAMES}")
        print(f"history dt     : {DT} sec (interpolated)")
        print(f"frame rate     : {FRAME_RATE} Hz (from Gazebo)")
        print(f"socket         : {SOCKET_PATH}")
        print()
        print("Waiting for human + robot states...")
        print()


    def select_nearest(self, humans, robot):
        """3 humans closest to the robot, sticky (see DYNAMIC_HUMANS)."""
        rx, ry = float(robot["x"]), float(robot["y"])
        d = {int(h["id"]): math.hypot(float(h["x"]) - rx, float(h["y"]) - ry) for h in humans}
        by_id = {int(h["id"]): h for h in humans}
        cur = [i for i in (self.rmf_ids or []) if i in d]
        ranked = sorted(d, key=d.get)
        if len(cur) == EXPECTED_HUMANS:
            new = list(cur)
            for cand in ranked:
                if cand in new:
                    continue
                far = max(new, key=d.get)
                if d[cand] < d[far] - DYN_HYST:
                    new[new.index(far)] = cand
                else:
                    break
        else:
            new = ranked[:EXPECTED_HUMANS]
        new = sorted(new)
        return [by_id[i] for i in new], new != sorted(cur)

    # ======================================================
    # ROS state callbacks
    # ======================================================

    def frame_cb(self, msg):

        try:
            frame = json.loads(msg.data)

            humans = frame["humans"]
            robot = frame["robot"]
            sim_time = float(frame["sim_time"])

            with self.state_lock:
                self.latest_humans = humans
                self.latest_robot = robot
                self.latest_sim_time = sim_time

        except Exception as e:
            self.get_logger().error(
                f"state_frame parse error: {e}"
            )
            return

        # One Gazebo simulation-time frame -> one history update.
        # No independent wall-clock resampling here.
        self.sample_timer_cb()


    # ======================================================
    # 10 Hz frame handling (JMID history dt stays 0.25 s)
    # ======================================================

    def sample_timer_cb(self):

        with self.state_lock:

            if (
                self.latest_humans is None
                or self.latest_robot is None
                or self.latest_sim_time is None
            ):
                return

            humans = sorted(
                self.latest_humans,
                key=lambda h: h["id"]
            )

            robot = dict(
                self.latest_robot
            )

            sim_time = float(
                self.latest_sim_time
            )


        if (len(humans) < EXPECTED_HUMANS) if DYNAMIC_HUMANS else (len(humans) != EXPECTED_HUMANS):

            print(
                f"\rWaiting: humans={len(humans)}",
                end="",
                flush=True
            )

            return


        # --------------------------------------------------
        # Stable ID mapping
        # --------------------------------------------------

        all_humans = humans
        if DYNAMIC_HUMANS:
            humans, changed = self.select_nearest(humans, robot)
            if changed:
                print()
                print("Nearest-3 humans:", [h["id"] for h in humans])

        current_ids = [
            h["id"]
            for h in humans
        ]


        if self.rmf_ids is None:

            self.rmf_ids = current_ids

            self.id_mapping = {
                rid: idx
                for idx, rid
                in enumerate(self.rmf_ids)
            }

            print("RMF -> JMID mapping")

            for rid, idx in self.id_mapping.items():
                print(
                    f"  agent{rid} -> {idx}"
                )

            print()


        elif current_ids != self.rmf_ids and DYNAMIC_HUMANS:

            # history of every human is kept: just remap
            self.rmf_ids = current_ids
            self.id_mapping = {
                rid: idx
                for idx, rid
                in enumerate(self.rmf_ids)
            }

        elif current_ids != self.rmf_ids:

            print()
            print(
                "Human IDs changed. "
                "Resetting history."
            )

            self.rmf_ids = current_ids

            self.id_mapping = {
                rid: idx
                for idx, rid
                in enumerate(self.rmf_ids)
            }

            self.raw.clear()


        # --------------------------------------------------
        # Store current raw 10 Hz frame
        # --------------------------------------------------

        if self.raw and sim_time <= self.raw[-1]["sim_time"] + TIME_TOL:
            if sim_time < self.raw[-1]["sim_time"] - TIME_TOL:
                print()
                print("Sim time went backwards. Resetting history.")
                self.raw.clear()
            else:
                return  # duplicate frame

        self.raw.append(
            {
                "sim_time": float(sim_time),
                "humans": {
                    int(h["id"]): (float(h["x"]), float(h["y"]))
                    for h in all_humans
                },
                "robot": (
                    float(robot["x"]),
                    float(robot["y"]),
                    float(robot.get("yaw", 0.0)),
                ),
            }
        )

        while (
            len(self.raw) > 2
            and self.raw[1]["sim_time"] < sim_time - RAW_BUFFER_SPAN
        ):
            self.raw.popleft()

        self.stats["frames"] += 1

        oldest = self.raw[0]["sim_time"]
        have = min(sim_time - oldest, HISTORY_SPAN)

        print(
            "\r"
            f"history={have:.2f}/{HISTORY_SPAN:.2f}s  "
            f"inference={'BUSY' if self.inference_running else 'READY'}",
            end="",
            flush=True
        )

        # Need >= 1.25 s of history to build 6 frames at 0.25 s
        if sim_time - oldest < HISTORY_SPAN - TIME_TOL:
            return

        # Do not build inference backlog
        if self.inference_running:
            self.stats["skipped_busy"] += 1
            return

        # --------------------------------------------------
        # Build 6-frame / 0.25 s JMID history ending at t0
        # --------------------------------------------------

        frames = [
            self.sample_history_frame(
                sim_time - DT * (NUM_FRAMES - 1 - k)
            )
            for k in range(NUM_FRAMES)
        ]

        history = {
            "dt":
                DT,

            "num_frames":
                NUM_FRAMES,

            "num_humans":
                EXPECTED_HUMANS,

            "rmf_ids":
                self.rmf_ids,

            "id_mapping": {
                str(k): v
                for k, v
                in self.id_mapping.items()
            },

            "frames":
                frames
        }


        # --------------------------------------------------
        # EXACT state snapshot used for this JMID request
        #
        # This MUST travel together with the corresponding
        # JMID prediction. SICNav must NOT combine the prediction
        # with a newer ROS state.
        # --------------------------------------------------
        snapshot_t0 = {
            "humans": [
                {
                    "id": int(h["id"]),
                    "x": float(h["x"]),
                    "y": float(h["y"]),
                    "vx": float(h.get("vx", 0.0)),
                    "vy": float(h.get("vy", 0.0)),
                }
                for h in humans
            ],

            "robot": {
                "x": float(robot["x"]),
                "y": float(robot["y"]),
                "yaw": float(robot.get("yaw", 0.0)),
                "v": float(robot.get("v", 0.0)),
                "omega": float(robot.get("omega", 0.0)),
            },

            "humans_all": [
                {
                    "id": int(h["id"]),
                    "x": float(h["x"]),
                    "y": float(h["y"]),
                    "vx": float(h.get("vx", 0.0)),
                    "vy": float(h.get("vy", 0.0)),
                }
                for h in all_humans
            ],

            # Diagnostic timestamp only.
            # The important synchronization is that state and
            # prediction originate from this same captured frame.
            "capture_wall_time": time.time(),
            "sim_time": float(sim_time),
        }

        self.request_seq += 1
        snapshot_t0["seq"] = self.request_seq

        self.inference_running = True
        self.stats["requests"] += 1

        self.infer_pool.submit(
            self.run_jmid_request,
            history,
            snapshot_t0
        )


    # ======================================================
    # Interpolate a history frame at sim time t
    # ======================================================

    def sample_history_frame(self, t):

        raw = self.raw

        # find bracketing frames a.time <= t <= b.time
        b_idx = len(raw) - 1
        while b_idx > 0 and raw[b_idx - 1]["sim_time"] >= t - TIME_TOL:
            b_idx -= 1

        b = raw[b_idx]
        a = raw[b_idx - 1] if b_idx > 0 else b

        span = b["sim_time"] - a["sim_time"]
        if span <= TIME_TOL or t >= b["sim_time"] - TIME_TOL:
            alpha = 1.0
        else:
            alpha = min(max((t - a["sim_time"]) / span, 0.0), 1.0)

        def lerp(p, q):
            return p + alpha * (q - p)

        humans = []
        for rid in self.rmf_ids:
            ax, ay = a["humans"][rid]
            bx, by = b["humans"][rid]
            humans.append(
                {
                    "jmid_id": self.id_mapping[rid],
                    "rmf_id": rid,
                    "x": lerp(ax, bx),
                    "y": lerp(ay, by),
                }
            )

        rax, ray, rayaw = a["robot"]
        rbx, rby, rbyaw = b["robot"]
        dyaw = math.atan2(
            math.sin(rbyaw - rayaw),
            math.cos(rbyaw - rayaw),
        )

        return {
            "time": float(t),
            "humans": humans,
            "robot": {
                "x": lerp(rax, rbx),
                "y": lerp(ray, rby),
                "yaw": rayaw + alpha * dyaw,
            },
        }


    # ======================================================
    # Socket -> persistent Python3.8 JMID worker
    # ======================================================

    def run_jmid_request(self, history, snapshot_t0):

        start = time.perf_counter()

        try:

            req = {
                "cmd": "predict",
                "history": history
            }


            sock = socket.socket(
                socket.AF_UNIX,
                socket.SOCK_STREAM
            )

            sock.settimeout(30.0)

            sock.connect(
                SOCKET_PATH
            )


            payload = (
                json.dumps(
                    req,
                    separators=(",", ":")
                )
                + "\n"
            ).encode()


            sock.sendall(payload)


            data = b""

            while True:

                chunk = sock.recv(
                    65536
                )

                if not chunk:
                    break

                data += chunk

                if b"\n" in data:
                    break


            sock.close()


            response = json.loads(
                data.split(
                    b"\n",
                    1
                )[0]
            )


            latency_ms = (
                time.perf_counter()
                - start
            ) * 1000.0


            if not response.get("ok", False):

                raise RuntimeError(
                    response.get(
                        "error",
                        "JMID worker error"
                    )
                )


            result = {
                "ok":
                    True,

                "request_id":
                    response["request_id"],

                "rmf_ids":
                    list(history["rmf_ids"]),

                # Exact Gazebo/RMF state corresponding to
                # the final history frame used by this JMID request.
                "humans_t0":
                    snapshot_t0["humans"],

                "robot_t0":
                    snapshot_t0["robot"],

                "humans_all_t0":
                    snapshot_t0["humans_all"],

                "capture_wall_time":
                    snapshot_t0["capture_wall_time"],

                "sim_time_t0":
                    snapshot_t0["sim_time"],

                "seq":
                    snapshot_t0["seq"],

                "forecast_shape":
                    response["forecast_shape"],

                "log_prob_shape":
                    response["log_prob_shape"],

                "forecast":
                    response["forecast"],

                "log_prob":
                    response["log_prob"],

                "latency_ms":
                    latency_ms
            }


            self.result_queue.put(
                result
            )


        except Exception as e:

            self.result_queue.put(
                {
                    "ok": False,
                    "error": str(e)
                }
            )


        finally:

            self.inference_running = False


    # ======================================================
    # ROS publication
    # ======================================================

    def result_timer_cb(self):

        self.print_stats()

        while not self.result_queue.empty():

            result = self.result_queue.get()


            if not result.get("ok", False):

                self.get_logger().error(
                    "JMID request failed: "
                    + result.get(
                        "error",
                        "unknown error"
                    )
                )

                continue


            # ------------------------------------------------
            # Full prediction
            # ------------------------------------------------

            msg = String()

            msg.data = json.dumps(
                result,
                separators=(",", ":")
            )

            self.pred_pub.publish(
                msg
            )


            # ------------------------------------------------
            # Small debug/status topic
            # ------------------------------------------------

            status = {
                "request_id":
                    result["request_id"],

                "rmf_ids":
                    result["rmf_ids"],

                "forecast_shape":
                    result["forecast_shape"],

                "log_prob_shape":
                    result["log_prob_shape"],

                "latency_ms":
                    round(
                        result["latency_ms"],
                        2
                    )
            }


            status_msg = String()

            status_msg.data = json.dumps(
                status
            )

            self.status_pub.publish(
                status_msg
            )


            self.stats["results"] += 1
            self.stats["latency_sum"] += result["latency_ms"]
            self.stats["latency_max"] = max(
                self.stats["latency_max"], result["latency_ms"]
            )


    def print_stats(self):

        now = time.time()
        elapsed = now - self.stats_wall_start
        if elapsed < STATS_PERIOD:
            return

        st = self.stats
        mean_lat = (
            st["latency_sum"] / st["results"]
            if st["results"] else float("nan")
        )

        line = (
            f"[rate] frames {st['frames'] / elapsed:5.1f} Hz | "
            f"JMID pred {st['results'] / elapsed:5.1f} Hz | "
            f"latency mean {mean_lat:6.1f} / max {st['latency_max']:6.1f} ms | "
            f"skipped(busy) {st['skipped_busy']}"
        )

        print()
        print(line)

        status_msg = String()
        status_msg.data = json.dumps(
            {
                "type": "rate",
                "frame_hz": st["frames"] / elapsed,
                "pred_hz": st["results"] / elapsed,
                "latency_mean_ms": mean_lat if st["results"] else None,
                "latency_max_ms": st["latency_max"],
                "skipped_busy": st["skipped_busy"],
            }
        )
        self.status_pub.publish(status_msg)

        for k in st:
            st[k] = 0 if isinstance(st[k], int) else 0.0
        self.stats_wall_start = now


def main():

    rclpy.init()

    node = LiveJMIDBridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.infer_pool.shutdown(
            wait=False
        )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
