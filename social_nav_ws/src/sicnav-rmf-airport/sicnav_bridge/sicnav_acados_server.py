#!/usr/bin/env python3

import os
import sys
import runpy
import json
import socket
import time
import math
import traceback

import numpy as np

# Teammate layout: ~/sicnav/{upstream/safe-interactive-crowdnav,scripts,logs}
SICNAV_HOME = os.environ.get("SICNAV_HOME", os.path.expanduser("~/sicnav"))

REPO = os.path.join(SICNAV_HOME, "upstream/safe-interactive-crowdnav")
# Teammate keeps a copy in ~/sicnav/scripts; otherwise use the one in this repo.
INIT_SCRIPT = os.environ.get("SICNAV_INIT_SCRIPT") or next(
    (p for p in (
        os.path.join(SICNAV_HOME, "scripts/sicnav_acados_worker.py"),
        os.path.join(os.path.dirname(os.path.abspath(__file__)),
                     "../tools/diagnostics/sicnav_acados_worker.py"),
    ) if os.path.exists(p)),
    os.path.join(SICNAV_HOME, "scripts/sicnav_acados_worker.py"),
)
# SICNAV_ACADOS_SOCK: alternate socket (offline benchmark runs several servers)
SOCKET_PATH = os.environ.get("SICNAV_ACADOS_SOCK", "/tmp/sicnav_acados.sock")

os.chdir(REPO)
sys.path.insert(0, REPO)

from crowd_sim_plus.envs.utils.state_plus import (
    FullState,
    FullyObservableJointState,
)


print()
print("====================================")
print("Persistent SICNav / Acados Server")
print("====================================")
print("Loading cached SICNav solver...")
print()


# 기존에 성공한 초기화 스크립트 실행
ctx = runpy.run_path(INIT_SCRIPT)

policy = ctx["policy"]
env_config = ctx["env_config"]
policy_config = ctx["policy_config"]


# dummy solve 결과는 실제 Airport에 사용하지 않음
policy.reset_scenario_values()




# Optional per-solve debug dump (JSON lines): SICNAV_DEBUG_LOG=/path/file.jsonl
DEBUG_LOG = os.environ.get("SICNAV_DEBUG_LOG")


def write_debug(robot, humans, rmf_ids, human_states, MID_samples,
                mpc_state, v_cmd, omega_cmd, solve_ms, goal):
    x_plan = getattr(policy, "x_prev", None)
    off = policy.mpc_env.nx_r + policy.mpc_env.np_g
    debug_text = (policy.all_debug_text[-1]
                  if getattr(policy, "all_debug_text", None) else "")
    rec = {
        "robot": robot,
        "goal": goal,
        "humans": [
            {
                "id": int(rid),
                "x": float(hs.px), "y": float(hs.py),
                "vx": float(hs.vx), "vy": float(hs.vy),
                "v_pref": float(hs.v_pref),
                "gx": float(hs.gx), "gy": float(hs.gy),
                "r": float(hs.radius),
            }
            for rid, hs in zip(rmf_ids, human_states)
        ],
        # MID_samples [T, H*S, 2]: per time step, mean position of each human
        "mid_mean": [
            MID_samples[t].reshape(len(rmf_ids), -1, 2).mean(axis=1).round(3).tolist()
            for t in range(MID_samples.shape[0])
        ],
        "mpc_state_robot": np.asarray(mpc_state).ravel()[:policy.mpc_env.nx_r].round(4).tolist(),
        "plan_xy": (np.asarray(x_plan)[:2, :].round(3).tolist()
                    if x_plan is not None else None),
        # where the MPC's internal (ORCA) human model puts each human
        "plan_hum_xy": ([
            np.asarray(x_plan)[off + j * policy.mpc_env.nx_hum:off + j * policy.mpc_env.nx_hum + 2, :].round(3).tolist()
            for j in range(len(rmf_ids))
        ] if x_plan is not None else None),
        "v": v_cmd, "omega": omega_cmd,
        "success": bool(policy.mpc_sol_succ),
        "status": int(policy.prev_status),
        "solve_ms": solve_ms,
        "debug_text": str(debug_text)[-160:],
        "robot_radius": float(env_config.getfloat("robot", "radius")),
    }
    with open(DEBUG_LOG, "a") as f:
        f.write(json.dumps(rec) + "\n")


def normalize_humans(obj):
    """
    /sicnav/human_states JSON 형식이
    list 또는 {"humans": [...]} 둘 다 대응.
    """
    if isinstance(obj, list):
        return obj

    if isinstance(obj, dict):
        if "humans" in obj:
            return obj["humans"]

        if "states" in obj:
            return obj["states"]

    raise ValueError(
        "Unknown human_states JSON format"
    )


# --------------------------------------------------------------------------
# Long-horizon sub-goal (SICNAV_SUBGOAL=1)
#
# The MPC only looks 1-1.75 s ahead (JMID forecasts 2 s), but sidestepping a
# walker at 0.46 m/s needs 3-4 s. So before each solve, extrapolate every human
# at constant velocity for SICNAV_SUBGOAL_T s (default 6) against the robot
# driving straight to its goal. If one will come closer than SICNAV_SUBGOAL_DSAFE
# (1.2 m), the MPC goal is replaced by a point beside that human's predicted
# position (SICNAV_SUBGOAL_PASS = 1.3 m lateral clearance, 1.5 m past it).
# SICNav still handles the close interaction; once the encounter is resolved
# the real goal is restored. Side: away from the human's lateral offset, or the
# robot's right ("keep right") if it is straight ahead. Side for a walking
# human is decided in ITS frame: head-on / same direction -> keep the side of
# its path the robot is already on (default: both keep right / overtake on its
# left); crossing -> aim behind it on its path. The side chosen for a
# human is kept until its encounter ends (no left/right dithering), and is
# flipped once if the other side is clearly freer of other humans.
# --------------------------------------------------------------------------

SUBGOAL = os.environ.get("SICNAV_SUBGOAL", "0") == "1"
SG_T = float(os.environ.get("SICNAV_SUBGOAL_T", "6.0"))
SG_DSAFE = float(os.environ.get("SICNAV_SUBGOAL_DSAFE", "1.2"))
SG_PASS = float(os.environ.get("SICNAV_SUBGOAL_PASS", "1.3"))
SG_AHEAD = float(os.environ.get("SICNAV_SUBGOAL_AHEAD", "1.5"))
SG_V = float(os.environ.get("SICNAV_SUBGOAL_V", "0.45"))   # nominal robot speed
SG_MIN_SPEED = 0.2  # slower humans are treated as standing
SG_CROSS_COS = 0.5  # |cos(angle)| between its walking direction and the robot's way: <= -> crossing
sg_side = {}   # human id -> -1 (robot passes on its right) / +1 (left)


def plan_subgoal(robot, humans, goal):
    rx, ry = float(robot["x"]), float(robot["y"])
    gx, gy = float(goal["x"]), float(goal["y"])
    L = math.hypot(gx - rx, gy - ry)
    if L < 1.0:
        sg_side.clear()
        return goal, None
    ux, uy = (gx - rx) / L, (gy - ry) / L
    nx, ny = -uy, ux
    preds = []
    best = None
    for h in humans:
        hx, hy = float(h["x"]), float(h["y"])
        hvx, hvy = float(h.get("vx", 0.0)), float(h.get("vy", 0.0))
        px, py = hx - rx, hy - ry
        vx, vy = hvx - ux * SG_V, hvy - uy * SG_V
        vv = vx * vx + vy * vy
        tca = 0.0 if vv < 1e-9 else min(max(-(px * vx + py * vy) / vv, 0.0), SG_T)
        dmin = math.hypot(px + vx * tca, py + vy * tca)
        hxt, hyt = hx + hvx * tca, hy + hvy * tca
        along = (hxt - rx) * ux + (hyt - ry) * uy
        preds.append((int(h["id"]), hxt, hyt, tca))
        if dmin < SG_DSAFE and -0.5 < along < L + 1.0:
            if best is None or tca < best[0]:
                best = (tca, int(h["id"]), hx, hy, hvx, hvy, hxt, hyt)
    active = {best[1]} if best else set()
    for k in list(sg_side):
        if k not in active:
            del sg_side[k]
    if best is None:
        return goal, None
    tca, hid, hx, hy, hvx, hvy, hxt, hyt = best
    sp = math.hypot(hvx, hvy)

    def clamp(cx, cy):
        # keep the sub-goal at least 1 m ahead and never beyond the real goal
        a = (cx - rx) * ux + (cy - ry) * uy
        l = (cx - rx) * nx + (cy - ry) * ny
        a = min(max(a, 1.0), L)
        return rx + ux * a + nx * l, ry + uy * a + ny * l

    def free_of_others(cx, cy):
        return min([math.hypot(cx - ox, cy - oy) for (oid, ox, oy, ot) in preds if oid != hid] or [9.0])

    if sp < SG_MIN_SPEED:
        # standing / very slow: pass beside it in the robot's frame
        lat = (hxt - rx) * nx + (hyt - ry) * ny
        along = (hxt - rx) * ux + (hyt - ry) * uy

        def cand(s):
            return clamp(rx + ux * (along + SG_AHEAD) + nx * (lat + s * SG_PASS),
                         ry + uy * (along + SG_AHEAD) + ny * (lat + s * SG_PASS))
        if hid not in sg_side:
            s = -1 if abs(lat) < 0.3 else (-1 if lat > 0 else 1)
            if free_of_others(*cand(s)) < 1.0 and free_of_others(*cand(-s)) > free_of_others(*cand(s)) + 0.5:
                s = -s
            sg_side[hid] = ("beside_robot", s)
        cx, cy = cand(sg_side[hid][1])
        return {"x": cx, "y": cy}, {"human": hid, "tca": round(tca, 2), "side": sg_side[hid]}

    # moving human: decide in ITS frame (d = walking direction, m = its left)
    dx_, dy_ = hvx / sp, hvy / sp
    mx, my = -dy_, dx_
    cosang = dx_ * ux + dy_ * uy
    if hid not in sg_side:
        if abs(cosang) <= SG_CROSS_COS:
            sg_side[hid] = ("behind", 0)
        else:
            c = mx * (rx - hx) + my * (ry - hy)      # robot's side of the human's line
            # head-on (cos < 0): its left == robot's right ("keep right");
            # same direction (cos > 0): overtake on its left
            s = (1 if c > 0 else -1) if abs(c) > 0.3 else 1

            def c2(s_):
                return clamp(hxt + mx * s_ * SG_PASS, hyt + my * s_ * SG_PASS)
            if free_of_others(*c2(s)) < 1.0 and free_of_others(*c2(-s)) > free_of_others(*c2(s)) + 0.5:
                s = -s
            sg_side[hid] = ("beside", s)
    kind, s = sg_side[hid]
    if kind == "behind":
        # crossing: aim at the point it is leaving, behind it on its path
        cx, cy = clamp(hxt - dx_ * SG_PASS, hyt - dy_ * SG_PASS)
    else:
        # beside it and SG_AHEAD past it along its path (the way the robot passes it)
        cx, cy = clamp(hxt + mx * s * SG_PASS - dx_ * SG_AHEAD, hyt + my * s * SG_PASS - dy_ * SG_AHEAD)
    return {"x": cx, "y": cy}, {"human": hid, "tca": round(tca, 2), "side": [kind, s]}


# --------------------------------------------------------------------------
# Safety shield / backup controller (SICNAV_SHIELD=1)
#
# SICNav's real-time solve (SQP 4 / QP 5) fails in crowded moments; it then
# replays the shifted previous plan, which can drive the robot into people or
# make it turn around and flee. The shield takes over when
#   * the MPC failed SHIELD_FAILS (2) times in a row, or
#   * holding the MPC command for SHIELD_CHECK_T (1.5 s) would bring the robot
#     within SHIELD_DCHECK (0.6 m) of a human extrapolated at constant velocity.
# It then picks, from a grid of (v, omega) held for SHIELD_T (2.5 s), the one
# with the largest clearance (capped at SHIELD_DCAP) that still makes progress
# to the (sub)goal (dynamic-window style). Otherwise the SICNav command is kept.
# --------------------------------------------------------------------------

SHIELD = os.environ.get("SICNAV_SHIELD", "0") == "1"
SHIELD_FAILS = int(os.environ.get("SICNAV_SHIELD_FAILS", "2"))
SHIELD_CHECK_T = 1.5
SHIELD_DCHECK = float(os.environ.get("SICNAV_SHIELD_DCHECK", "0.6"))
SHIELD_T = 2.5
SHIELD_DCAP = 1.2
SHIELD_DT = 0.1
shield_state = {"fails": 0}


def _rollout_clearance(x, y, yaw, v, w, humans, T):
    """Min distance to the humans (constant velocity) while holding (v, w)."""
    dmin = 1e9
    n = int(round(T / SHIELD_DT))
    for k in range(1, n + 1):
        t = k * SHIELD_DT
        if abs(w) > 1e-3:
            xr = x + v / w * (math.sin(yaw + w * t) - math.sin(yaw))
            yr = y - v / w * (math.cos(yaw + w * t) - math.cos(yaw))
        else:
            xr = x + v * t * math.cos(yaw)
            yr = y + v * t * math.sin(yaw)
        for (hx, hy, hvx, hvy) in humans:
            d = math.hypot(hx + hvx * t - xr, hy + hvy * t - yr)
            if d < dmin:
                dmin = d
    return dmin, (xr, yr)


def shield(robot, humans, goal, v_cmd, w_cmd, mpc_ok):
    x, y, yaw = float(robot["x"]), float(robot["y"]), float(robot["yaw"])
    hs = [(float(h["x"]), float(h["y"]), float(h.get("vx", 0.0)), float(h.get("vy", 0.0))) for h in humans]
    shield_state["fails"] = 0 if mpc_ok else shield_state["fails"] + 1
    reason = None
    if shield_state["fails"] >= SHIELD_FAILS:
        reason = "mpc_fail"
    else:
        dmin, _ = _rollout_clearance(x, y, yaw, v_cmd, w_cmd, hs, SHIELD_CHECK_T)
        if dmin < SHIELD_DCHECK:
            reason = "predicted_contact"
    if reason is None:
        return v_cmd, w_cmd, None
    gx, gy = float(goal["x"]), float(goal["y"])
    d0 = math.hypot(gx - x, gy - y)
    best = None
    for v in (-0.15, 0.0, 0.1, 0.2, 0.3, 0.4, 0.46):
        for i in range(-7, 8):
            w = 1.6 * i / 7.0
            clear, (xe, ye) = _rollout_clearance(x, y, yaw, v, w, hs, SHIELD_T)
            progress = d0 - math.hypot(gx - xe, gy - ye)
            score = 3.0 * min(clear, SHIELD_DCAP) + 0.5 * progress - 0.3 * (v < 0) - 0.05 * abs(w)
            if clear < 0.5:
                score -= 10.0
            if best is None or score > best[0]:
                best = (score, v, w, clear)
    return best[1], best[2], {"reason": reason, "clear": round(best[3], 2)}



# --------------------------------------------------------------------------
# Final approach (SICNAV_ARRIVE=1)
#
# A nonholonomic robot that ends up beside its goal (e.g. after a detour) can
# get stuck: the 1 s MPC prefers standing still to turning around, so it parks
# ~0.4 m from the goal. Within ARRIVE_R of the goal, when SICNav commands
# (almost) nothing and nobody is within ARRIVE_CLEAR, turn toward the goal and
# drive in with a simple proportional controller.
# --------------------------------------------------------------------------

ARRIVE = os.environ.get("SICNAV_ARRIVE", "0") == "1"
ARRIVE_R = 1.0
ARRIVE_CLEAR = 1.0


def arrive_assist(robot, humans, goal, v_cmd, w_cmd):
    x, y, yaw = float(robot["x"]), float(robot["y"]), float(robot["yaw"])
    gx, gy = float(goal["x"]), float(goal["y"])
    d = math.hypot(gx - x, gy - y)
    if d > ARRIVE_R or abs(v_cmd) > 0.05:
        return v_cmd, w_cmd, None
    if any(math.hypot(float(h["x"]) - x, float(h["y"]) - y) < ARRIVE_CLEAR for h in humans):
        return v_cmd, w_cmd, None
    err = math.atan2(gy - y, gx - x) - yaw
    err = math.atan2(math.sin(err), math.cos(err))
    w = max(-1.0, min(1.0, 2.0 * err))
    v = 0.0 if abs(err) > 0.5 else max(0.08, min(0.3, 0.6 * d))
    return v, w, {"dist": round(d, 2)}



def solve_request(req):

    robot = req["robot"]
    humans_raw = normalize_humans(
        req["humans"]
    )
    pred = req["prediction"]
    goal = req["goal"]
    final_goal = dict(goal)
    # sub-goal / shield / arrive see every human when the bridge sends them
    # (SICNAV_DYNAMIC_HUMANS), not only the 3 the MPC models
    humans_layers = pred.get("humans_all_t0") or humans_raw
    subgoal_info = None
    if SUBGOAL:
        goal, subgoal_info = plan_subgoal(robot, humans_layers, goal)

    forecast = np.asarray(
        pred["forecast"],
        dtype=np.float64
    )

    log_prob = np.asarray(
        pred["log_prob"],
        dtype=np.float64
    )

    rmf_ids = [
        int(x)
        for x in pred["rmf_ids"]
    ]


    # --------------------------------------------------
    # Shape validation
    # --------------------------------------------------

    if forecast.shape != (3, 15, 9, 2):
        raise ValueError(
            "forecast shape is "
            + str(forecast.shape)
        )

    if log_prob.shape != (3, 15):
        raise ValueError(
            "log_prob shape is "
            + str(log_prob.shape)
        )


    # --------------------------------------------------
    # 사람 순서를 JMID index와 정확히 맞춤
    #
    # rmf_ids = [11,12,13]
    # forecast[0] = agent11
    # forecast[1] = agent12
    # forecast[2] = agent13
    # --------------------------------------------------

    human_by_id = {
        int(h["id"]): h
        for h in humans_raw
    }

    humans = [
        human_by_id[h_id]
        for h_id in rmf_ids
    ]


    # --------------------------------------------------
    # Original SICNav:
    #
    # forecasts = top_k_forecasts[:,:,1:,:]
    #
    # t0 제거:
    # [3,15,9,2] -> [3,15,8,2]
    # --------------------------------------------------

    forecasts = forecast[:, :, 1:, :]


    # joint JMID는 15개의 joint log-weight 사용
    forecasts_init_weights = log_prob[0, :]


    # --------------------------------------------------
    # Robot FullState
    # --------------------------------------------------

    yaw = float(robot["yaw"])
    v = float(robot.get("v", 0.0))
    omega = float(robot.get("omega", 0.0))

    robot_state = FullState(
        px=float(robot["x"]),
        py=float(robot["y"]),

        vx=v * math.cos(yaw),
        vy=v * math.sin(yaw),

        radius=env_config.getfloat(
            "robot",
            "radius"
        ),

        gx=float(goal["x"]),
        gy=float(goal["y"]),

        v_pref=policy.pref_vel_rob,

        theta=yaw,
        omega=omega,
    )

    # 원본 convert_to_mpc_state_vector가 사용
    robot_state.lvel = v
    robot_state.v_dot = 0.0
    robot_state.omega_dot = 0.0


    # --------------------------------------------------
    # Human FullState
    #
    # 원본 SICNav predict()와 동일:
    # - JMID 첫 미래점 평균 → pseudo goal
    # - prediction 속도 → v_pref
    # --------------------------------------------------

    human_states = []

    human_radius = policy.human_radius

    for h_idx, h in enumerate(humans):

        gx = float(
            np.mean(
                forecasts[
                    h_idx, :, 0, 0
                ]
            )
        )

        gy = float(
            np.mean(
                forecasts[
                    h_idx, :, 0, 1
                ]
            )
        )

        diffs = np.diff(
            forecasts[
                h_idx, :, :, :
            ],
            axis=1
        )

        speeds = (
            np.linalg.norm(
                diffs,
                axis=2
            )
            /
            policy.time_step
        )

        v_pref = float(
            np.max(speeds)
        )

        vx = float(h.get("vx", 0.0))
        vy = float(h.get("vy", 0.0))

        theta = (
            math.atan2(vy, vx)
            if abs(vx) + abs(vy) > 1e-8
            else 0.0
        )

        human_states.append(
            FullState(
                px=float(h["x"]),
                py=float(h["y"]),

                vx=vx,
                vy=vy,

                radius=human_radius,

                gx=gx,
                gy=gy,

                v_pref=v_pref,

                theta=theta,
            )
        )


    # 첫 실험에서는 Airport 벽 제외.
    # 사람 interaction만 실제 데이터로 검증.
    joint_state = FullyObservableJointState(
        robot_state,
        human_states,
        []
    )


    # --------------------------------------------------
    # Robot reference trajectory
    # --------------------------------------------------

    policy.gen_ref_traj(
        joint_state
    )

    goal_states, goal_actions = (
        policy.get_ref_traj(
            joint_state
        )
    )


    # --------------------------------------------------
    # SICNav state vector
    # --------------------------------------------------

    mpc_state = (
        policy.convert_to_mpc_state_vector(
            joint_state,

            policy.mpc_env.nx_r,
            policy.mpc_env.np_g,
            policy.mpc_env.nX_hums,

            forecasts_init_weights,

            get_numpy=True,
        )
    )


    # --------------------------------------------------
    # JMID:
    #
    # [3,15,8,2]
    #       ↓
    # t,(human*sample),xy
    #       ↓
    # [8,45,2]
    #
    # horiz=4 → t0~t4 필요
    #       ↓
    # [5,45,2]
    # --------------------------------------------------

    MID_samples = (
        forecasts
        .transpose(2, 0, 1, 3)
        .reshape(
            forecasts.shape[2],
            forecasts.shape[0]
            * forecasts.shape[1],
            2
        )
    )

    MID_samples = MID_samples[
        :policy.horiz + 1
    ]


    # --------------------------------------------------
    # 실제 SICNav / Acados solve
    # --------------------------------------------------

    start = time.perf_counter()

    mpc_action = policy.select_action(
        mpc_state,
        joint_state,
        goal_states,
        goal_actions,

        MID_samples=MID_samples,
    )

    solve_ms = (
        time.perf_counter() - start
    ) * 1000.0


    v_cmd = float(
        mpc_action[0]
    )

    omega_cmd = float(
        mpc_action[1]
    )


    shield_info = None
    if SHIELD:
        v_cmd, omega_cmd, shield_info = shield(
            robot, humans_layers, goal, v_cmd, omega_cmd, bool(policy.mpc_sol_succ))

    arrive_info = None
    if ARRIVE and shield_info is None:
        v_cmd, omega_cmd, arrive_info = arrive_assist(robot, humans_layers, final_goal, v_cmd, omega_cmd)

    # original predict()에서 하는 update
    policy.prev_lvel = v_cmd
    policy.traj_step += 1


    result = {
        "ok": True,

        "v": v_cmd,
        "omega": omega_cmd,

        "solve_ms": round(
            solve_ms,
            3
        ),

        "acados_status": int(
            policy.prev_status
        ),

        "sqp_iter": int(
            policy.prev_num_iter
        ),

        "mpc_success": bool(
            policy.mpc_sol_succ
        ),

        "mid_shape": list(
            MID_samples.shape
        ),

        "rmf_ids": rmf_ids,
        "subgoal": ([round(goal["x"], 3), round(goal["y"], 3)] if subgoal_info else None),
        "subgoal_info": subgoal_info,
        "shield": shield_info,
        "arrive": arrive_info,
    }

    if DEBUG_LOG:
        write_debug(robot, humans, rmf_ids, human_states, MID_samples,
                    mpc_state, v_cmd, omega_cmd, solve_ms, goal)

    print()
    print("====================================")
    print("LIVE SICNAV SOLVE")
    print("====================================")
    print("v            :", v_cmd)
    print("omega        :", omega_cmd)
    print("solve_ms     :", solve_ms)
    print("status       :", policy.prev_status)
    print("SQP iter     :", policy.prev_num_iter)
    print("MPC success  :", policy.mpc_sol_succ)
    print("MID shape    :", MID_samples.shape)
    print()

    return result


# ============================================================
# UNIX socket server
# ============================================================

if os.path.exists(SOCKET_PATH):
    os.remove(SOCKET_PATH)

server = socket.socket(
    socket.AF_UNIX,
    socket.SOCK_STREAM
)

server.bind(SOCKET_PATH)
server.listen(4)


print()
print("====================================")
print("SICNAV SERVER READY")
print("====================================")
print("socket :", SOCKET_PATH)
print("TB4 command publishing: DISABLED")
print()


def recv_line(conn):

    data = b""

    while True:

        chunk = conn.recv(65536)

        if not chunk:
            break

        data += chunk

        if b"\n" in data:
            break

    return data.split(
        b"\n",
        1
    )[0]


def send_json(conn, obj):

    conn.sendall(
        (
            json.dumps(
                obj,
                separators=(",", ":")
            )
            + "\n"
        ).encode()
    )


try:

    while True:

        conn, _ = server.accept()

        try:

            raw = recv_line(conn)

            if not raw:
                continue

            req = json.loads(
                raw.decode()
            )

            if req.get("cmd") == "ping":

                send_json(
                    conn,
                    {
                        "ok": True,
                        "status":
                            "SICNAV_READY"
                    }
                )

            elif req.get("cmd") == "reset":

                # new episode (offline benchmark): drop warm start / history
                policy.reset_scenario_values()
                sg_side.clear()
                shield_state["fails"] = 0
                send_json(conn, {"ok": True})

            elif req.get("cmd") == "solve":

                send_json(
                    conn,
                    solve_request(req)
                )

            else:

                send_json(
                    conn,
                    {
                        "ok": False,
                        "error":
                            "unknown command"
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
