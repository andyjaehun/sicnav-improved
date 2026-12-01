#!/usr/bin/env python3

import os
import sys
import json
import math
import socket
import configparser
import traceback

import numpy as np

# Teammate layout: ~/sicnav/{upstream/safe-interactive-crowdnav,scripts,logs}
SICNAV_HOME = os.environ.get("SICNAV_HOME", os.path.expanduser("~/sicnav"))

REPO = os.path.join(SICNAV_HOME, "upstream/safe-interactive-crowdnav")
# SICNAV_JMID_SOCK: alternate socket (offline benchmark runs several workers)
SOCKET_PATH = os.environ.get("SICNAV_JMID_SOCK", "/tmp/sicnav_jmid.sock")

ENV_CONFIG = os.path.join(
    REPO,
    "sicnav_diffusion/configs/env.config"
)

MID_CONFIG = os.path.join(
    REPO,
    "sicnav_diffusion/JMID/test_time_configs/mid_jp.yaml"
)

os.chdir(REPO)
sys.path.insert(0, REPO)

from sicnav_diffusion.JMID.mid_sim_wrapper import (
    HumanTrajectoryForecasterSim
)


def recv_line(conn):
    data = b""

    while True:
        chunk = conn.recv(65536)

        if not chunk:
            break

        data += chunk

        if b"\n" in data:
            break

    return data.split(b"\n", 1)[0]


def send_json(conn, obj):
    payload = (
        json.dumps(obj, separators=(",", ":"))
        + "\n"
    ).encode()

    conn.sendall(payload)


# ==========================================================
# JMID MODEL LOAD — 딱 한 번
# ==========================================================

print("==============================")
print("Persistent JMID Worker")
print("==============================")
print("Loading JMID model ONCE...")

env_config = configparser.RawConfigParser()
env_config.read(ENV_CONFIG)

# 지금 실험은 3 humans 고정
env_config.set(
    "sim",
    "human_num",
    "3"
)

forecaster = HumanTrajectoryForecasterSim(
    env_config=env_config,
    mid_config_file=MID_CONFIG
)

print("JMID READY")
print()


# ==========================================================
# Prediction helpers
# ==========================================================

CANON_DEFAULT = os.environ.get("SICNAV_JMID_CANON", "0") == "1"


def predict_frames(frames, rot=None):
    """JMID forecast (3 x S x 9 x 2) and log weights (3 x S) for a 6-frame
    history. rot (rad): predict in a frame rotated by rot, then rotate the
    forecast back to the world frame (the model is translation invariant)."""
    import math

    c, s = (math.cos(rot), math.sin(rot)) if rot is not None else (1.0, 0.0)
    rx = lambda p: c * float(p["x"]) - s * float(p["y"])
    ry = lambda p: s * float(p["x"]) + c * float(p["y"])

    forecaster.prev_states = [[] for _ in range(3)]
    forecaster.prev_robot_states = []
    for frame in frames:
        t = float(frame["time"])
        for h in sorted(frame["humans"], key=lambda h: h["jmid_id"]):
            forecaster.prev_states[int(h["jmid_id"])].append([rx(h), ry(h), t])
        robot = frame["robot"]
        forecaster.prev_robot_states.append([rx(robot), ry(robot), t])

    forecast, log_prob = forecaster.predict_ret_best()
    forecast = np.asarray(forecast)
    if rot is not None:
        # rows are points p' = R p with R = [[c, -s], [s, c]]; back: p^T = p'^T R
        forecast = forecast @ np.array([[c, -s], [s, c]])
    return forecast, np.asarray(log_prob)


# Walkers slower than this have no reliable heading: no preferred frame.
CANON_MIN_SPEED = 0.15
CANON_MERGE = math.radians(15.0)


def predict_canonical(frames):
    """Per-human canonical frame.

    The JMID checkpoint (sim_gen_sicnav_p_midjp, trained on CrowdSim where the
    robot drives along +y) is not rotation invariant: for a walker near the
    robot it predicts the right motion only when the walker moves along +y and
    badly under-predicts every other heading (a walker coming straight at a
    robot driving along x is predicted to stop). So each walking human is
    predicted in the scene rotated until that human walks along +y, and its
    forecast is rotated back. Humans with similar headings share one
    prediction; standing humans take the first one. 1-3 JMID calls.
    Joint samples of different calls do not correspond, so with more than one
    call the sample log weights are reset to uniform.
    """
    last = sorted(frames[-1]["humans"], key=lambda h: h["jmid_id"])
    prev = sorted(frames[-3]["humans"], key=lambda h: h["jmid_id"])   # 0.5 s earlier
    dt = float(frames[-1]["time"]) - float(frames[-3]["time"])
    groups = []          # [theta, [human idx]]
    standing = []
    for j in range(3):
        vx = (float(last[j]["x"]) - float(prev[j]["x"])) / dt
        vy = (float(last[j]["y"]) - float(prev[j]["y"])) / dt
        if math.hypot(vx, vy) < CANON_MIN_SPEED:
            standing.append(j)
            continue
        th = math.pi / 2 - math.atan2(vy, vx)
        for g in groups:
            if abs(math.atan2(math.sin(th - g[0]), math.cos(th - g[0]))) < CANON_MERGE:
                g[1].append(j)
                break
        else:
            groups.append([th, [j]])
    if not groups:
        return predict_frames(frames, None)
    groups[0][1].extend(standing)
    forecast = log_prob = None
    for th, members in groups:
        f, lp = predict_frames(frames, th)
        if forecast is None:
            forecast, log_prob = f.copy(), lp
        forecast[members] = f[members]
    if len(groups) > 1:
        log_prob = np.full(log_prob.shape, -math.log(log_prob.shape[1]))
    return forecast, log_prob


# ==========================================================
# UNIX socket
# ==========================================================

if os.path.exists(SOCKET_PATH):
    os.remove(SOCKET_PATH)

server = socket.socket(
    socket.AF_UNIX,
    socket.SOCK_STREAM
)

server.bind(SOCKET_PATH)
server.listen(5)

print("Listening:")
print(SOCKET_PATH)
print()

request_count = 0


try:

    while True:

        conn, _ = server.accept()

        try:

            raw = recv_line(conn)

            if not raw:
                conn.close()
                continue

            req = json.loads(
                raw.decode()
            )

            if req.get("cmd") == "ping":

                send_json(
                    conn,
                    {
                        "ok": True,
                        "status": "JMID_READY"
                    }
                )

                continue


            if req.get("cmd") != "predict":

                send_json(
                    conn,
                    {
                        "ok": False,
                        "error": "unknown command"
                    }
                )

                continue


            # Optional "seed": make the diffusion sampling reproducible
            # (offline benchmark, tools/bench). Live bridge never sends it.
            if req.get("seed") is not None:
                import random as _random
                import torch as _torch
                _s = int(req["seed"])
                _random.seed(_s)
                np.random.seed(_s)
                _torch.manual_seed(_s)

            history = req["history"]

            num_humans = int(
                history["num_humans"]
            )

            if num_humans != 3:

                raise RuntimeError(
                    f"worker currently expects 3 humans, "
                    f"got {num_humans}"
                )

            request_count += 1

            print(
                f"[request {request_count}] "
                f"running inference..."
            )

            frames = history["frames"]

            # Optional "rotate" (rad): one prediction in a rotated frame.
            # "canon" (or env SICNAV_JMID_CANON=1): per-human canonical frame,
            # see predict_canonical().
            if req.get("rotate") is not None:
                forecast, log_prob = predict_frames(frames, float(req["rotate"]))
            elif req.get("canon", CANON_DEFAULT):
                forecast, log_prob = predict_canonical(frames)
            else:
                forecast, log_prob = predict_frames(frames, None)

            print(
                f"[request {request_count}] "
                f"forecast={forecast.shape}, "
                f"log_prob={log_prob.shape}"
            )


            send_json(
                conn,
                {
                    "ok": True,

                    "request_id":
                        request_count,

                    "forecast_shape":
                        list(forecast.shape),

                    "log_prob_shape":
                        list(log_prob.shape),

                    "forecast":
                        forecast.tolist(),

                    "log_prob":
                        log_prob.tolist()
                }
            )


        except Exception as e:

            traceback.print_exc()

            try:
                send_json(
                    conn,
                    {
                        "ok": False,
                        "error": str(e)
                    }
                )
            except Exception:
                pass


        finally:
            conn.close()


finally:

    server.close()

    if os.path.exists(SOCKET_PATH):
        os.remove(SOCKET_PATH)
