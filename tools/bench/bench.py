#!/usr/bin/env python3
"""
Offline closed-loop benchmark for the JMID + SICNav pipeline (no Gazebo).

Uses the real jmid_worker.py and sicnav_acados_server.py (same requests as
live_jmid_bridge / live_sicnav_controller), but steps a light simulator
synchronously: the world waits for every JMID + SICNav call, so results do not
depend on compute speed (the real-time / Hz problem is handled separately) and
are reproducible (scripted humans, fixed JMID seeds).

  python3 tools/bench/bench.py --configs circle ellipse_cbf --seeds 0 1 --jobs 2
  python3 tools/bench/bench.py --summary bench_out/<run>   # re-print a table

Robot: unicycle with TurtleBot4 diffdrive limits (|v|<=0.46 m/s, a<=0.9 m/s^2,
|w|<=1.9 rad/s, alpha<=7.7 rad/s^2); command latency 1 step (0.1 s) by default.
Humans: tools/bench/scenarios.py (they ignore the robot).
Metrics: per episode in results.jsonl; summary table printed and in summary.txt.
"""

import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenarios as S          # noqa: E402
from configs import CONFIGS    # noqa: E402

PROJECT = os.path.abspath(os.path.join(HERE, "..", ".."))
REPO = os.path.join(PROJECT, "social_nav_ws/src/sicnav-rmf-airport")

DT = 0.1                 # control / sim step (10 Hz like the live loop)
HIST_DT, NF = 0.25, 6    # JMID history: 6 frames, 0.25 s apart
IDS = [11, 12, 13]
R_CONTACT = 0.5          # centre distance counted as contact (as analyze_run.py)
R_CLOSE = 1.0
V_MAX, A_MAX, W_MAX, AW_MAX = 0.46, 0.9, 1.9, 7.725
GOAL_TOL = 0.3
T_OFFSET = 100.0         # sim-time offset passed to JMID


# --------------------------------------------------------------------------
# servers
# --------------------------------------------------------------------------

def call(path, req, timeout=120.0):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect(path)
        s.sendall((json.dumps(req, separators=(",", ":")) + "\n").encode())
        data = b""
        while b"\n" not in data:
            chunk = s.recv(1 << 20)
            if not chunk:
                break
            data += chunk
    finally:
        s.close()
    return json.loads(data.split(b"\n", 1)[0])


class Servers:
    def __init__(self, name, env, outdir):
        self.name = name
        self.jsock = f"/tmp/bench_jmid_{name}.sock"
        self.asock = f"/tmp/bench_acados_{name}.sock"
        self.procs = []
        e = dict(os.environ)
        e.update(env)
        e.update({"SICNAV_JMID_SOCK": self.jsock, "SICNAV_ACADOS_SOCK": self.asock,
                  "OMP_NUM_THREADS": "2", "MKL_NUM_THREADS": "2", "OPENBLAS_NUM_THREADS": "2"})
        for sock in (self.jsock, self.asock):
            if os.path.exists(sock):
                os.remove(sock)
        for script, sock, log in (("jmid_worker.py", self.jsock, "jmid"),
                                  ("sicnav_acados_server.py", self.asock, "server")):
            logf = open(os.path.join(outdir, f"{name}_{log}.log"), "w")
            p = subprocess.Popen(
                ["bash", "-c", f"source ~/sicnav/env.sh >/dev/null 2>&1; cd '{REPO}'; "
                               f"exec python -u sicnav_bridge/{script}"],
                env=e, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
            self.procs.append((p, sock, logf.name))
        for p, sock, logname in self.procs:
            t0 = time.time()
            while not os.path.exists(sock):
                if p.poll() is not None or time.time() - t0 > 1800:
                    self.stop()
                    raise RuntimeError(f"{name}: server did not start, see {logname}")
                time.sleep(1.0)

    def stop(self):
        for p, sock, _ in self.procs:
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        for p, sock, _ in self.procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
            if os.path.exists(sock):
                os.remove(sock)


# --------------------------------------------------------------------------
# simulation
# --------------------------------------------------------------------------

class Robot:
    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw, self.v, self.w = x, y, yaw, 0.0, 0.0

    def step(self, cv, cw, dt, sub=5):
        cv = max(-V_MAX, min(V_MAX, cv))
        cw = max(-W_MAX, min(W_MAX, cw))
        h = dt / sub
        for _ in range(sub):
            self.v += max(-A_MAX * h, min(A_MAX * h, cv - self.v))
            self.w += max(-AW_MAX * h, min(AW_MAX * h, cw - self.w))
            self.yaw += self.w * h
            self.x += self.v * math.cos(self.yaw) * h
            self.y += self.v * math.sin(self.yaw) * h
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))


def sample(hist, t):
    """Linear interpolation of the stored world states at time t."""
    for k in range(len(hist) - 1, 0, -1):
        if hist[k - 1][0] <= t + 1e-9:
            a, b = hist[k - 1], hist[k]
            break
    else:
        a = b = hist[0]
    span = b[0] - a[0]
    al = 0.0 if span < 1e-9 else min(max((t - a[0]) / span, 0.0), 1.0)
    hum = [{"jmid_id": j, "rmf_id": IDS[j],
            "x": a[1][j][0] + al * (b[1][j][0] - a[1][j][0]),
            "y": a[1][j][1] + al * (b[1][j][1] - a[1][j][1])} for j in range(3)]
    dyaw = math.atan2(math.sin(b[2][2] - a[2][2]), math.cos(b[2][2] - a[2][2]))
    rob = {"x": a[2][0] + al * (b[2][0] - a[2][0]), "y": a[2][1] + al * (b[2][1] - a[2][1]),
           "yaw": a[2][2] + al * dyaw}
    # JMID resamples on int(time*100) ns: keep times positive (like sim time)
    # and rounded, or float truncation shifts the 0.25 s bins and drops frames.
    return {"time": round(t + T_OFFSET, 3) + 1e-6, "humans": hum, "robot": rob}


def run_episode(srv, scen, seed, latency=1, timeout=70.0, traj_path=None):
    humans = S.make(scen, seed)
    rob = Robot(S.START[0], S.START[1], 0.0)
    goal = {"x": S.GOAL[0], "y": S.GOAL[1]}
    snap = lambda t: (t, [(h.x, h.y) for h in humans], (rob.x, rob.y, rob.yaw))
    hist = [snap(-1.5 + 0.1 * k) for k in range(15)]   # standing still before t=0
    assert call(srv.asock, {"cmd": "reset"}).get("ok")
    queue = [(0.0, 0.0)] * latency
    t, step = 0.0, 0
    rec = {"t": [], "robot": [], "humans": [], "cmd": [], "succ": [], "solve_ms": [], "dist": []}
    reached = False
    while t < timeout - 1e-9:
        hist.append(snap(t))
        hist = hist[-30:]
        dists = [math.hypot(h.x - rob.x, h.y - rob.y) for h in humans]
        rec["t"].append(round(t, 2))
        rec["robot"].append([round(rob.x, 3), round(rob.y, 3), round(rob.yaw, 3), round(rob.v, 3), round(rob.w, 3)])
        rec["humans"].append([[round(h.x, 3), round(h.y, 3), round(h.vx, 3), round(h.vy, 3)] for h in humans])
        rec["dist"].append(min(dists))
        if math.hypot(goal["x"] - rob.x, goal["y"] - rob.y) < GOAL_TOL:
            reached = True
            break
        frames = [sample(hist, t - HIST_DT * (NF - 1 - k)) for k in range(NF)]
        tj = time.perf_counter()
        pj = call(srv.jsock, {"cmd": "predict", "seed": seed * 100003 + step,
                              "history": {"dt": HIST_DT, "num_frames": NF, "num_humans": 3, "rmf_ids": IDS,
                                          "id_mapping": {str(i): j for j, i in enumerate(IDS)},
                                          "frames": frames}})
        if not pj.get("ok"):
            raise RuntimeError(f"JMID error: {pj.get('error')}")
        rec.setdefault("jmid_ms", []).append((time.perf_counter() - tj) * 1000.0)
        humans_t0 = [{"id": IDS[j], "x": h.x, "y": h.y, "vx": h.vx, "vy": h.vy} for j, h in enumerate(humans)]
        robot_t0 = {"x": rob.x, "y": rob.y, "yaw": rob.yaw, "v": rob.v, "omega": rob.w}
        packet = {"rmf_ids": IDS, "forecast": pj["forecast"], "log_prob": pj["log_prob"],
                  "humans_t0": humans_t0, "robot_t0": robot_t0}
        res = call(srv.asock, {"cmd": "solve", "robot": robot_t0, "humans": humans_t0,
                               "prediction": packet, "goal": goal})
        if res.get("ok"):
            cmd = (float(res["v"]), float(res["omega"]))
            rec["succ"].append(bool(res.get("mpc_success")))
            rec.setdefault("shield", []).append(1 if res.get("shield") else 0)
            rec.setdefault("subgoal", []).append(1 if res.get("subgoal") else 0)
            rec["solve_ms"].append(float(res.get("solve_ms", 0.0)))
        else:
            cmd = (0.0, 0.0)
            rec["succ"].append(False)
            rec["solve_ms"].append(float("nan"))
        rec["cmd"].append([round(cmd[0], 3), round(cmd[1], 3)])
        queue.append(cmd)
        cv, cw = queue.pop(0)
        rob.step(cv, cw, DT)
        for h in humans:
            h.step(DT, rob)
        t += DT
        step += 1
    if traj_path:
        with open(traj_path, "w") as f:
            json.dump(rec, f)
    return metrics(rec, reached, t)


def metrics(rec, reached, t_end):
    R = np.array(rec["robot"])
    H = np.array(rec["humans"])          # T x 3 x 4
    d = np.array(rec["dist"])
    seg = np.hypot(np.diff(R[:, 0]), np.diff(R[:, 1]))
    path = float(seg.sum())
    straight = math.hypot(S.GOAL[0] - S.START[0], S.GOAL[1] - S.START[1])
    # robot inside the walking direction cone of a moving human, within 1.5 m
    front = 0
    for k in range(len(R)):
        for j in range(H.shape[1]):
            vx, vy = H[k, j, 2], H[k, j, 3]
            sp = math.hypot(vx, vy)
            if sp < 0.2:
                continue
            rx, ry = R[k, 0] - H[k, j, 0], R[k, 1] - H[k, j, 1]
            dd = math.hypot(rx, ry)
            if dd < 1.5 and (rx * vx + ry * vy) / (dd * sp + 1e-9) > 0.7:
                front += 1
                break
    w = R[:, 4]
    flips = int(np.sum((np.abs(w[1:]) > 0.15) & (np.abs(w[:-1]) > 0.15) & (np.sign(w[1:]) != np.sign(w[:-1]))))
    succ = rec["succ"]
    sms = [x for x in rec["solve_ms"] if x == x]
    return {
        "reached": reached,
        "time": round(t_end, 1) if reached else None,
        "min_dist": round(float(d.min()), 3),
        "contact_s": round(float((d < R_CONTACT).sum()) * DT, 1),
        "close_s": round(float((d < R_CLOSE).sum()) * DT, 1),
        "front_s": round(front * DT, 1),
        "path_eff": round(straight / path, 3) if reached and path > 0 else None,
        "reverse_s": round(float((R[:, 3] < -0.02).sum()) * DT, 1),
        "w_flips": flips,
        "ang_acc": round(float(np.mean(np.abs(np.diff(w)))) / DT, 3) if len(w) > 1 else 0.0,
        "succ_rate": round(float(np.mean(succ)), 3) if succ else None,
        "solve_ms": round(float(np.mean(sms)), 1) if sms else None,
        "solve_p95": round(float(np.percentile(sms, 95)), 1) if sms else None,
        "jmid_ms": round(float(np.mean(rec["jmid_ms"])), 1) if rec.get("jmid_ms") else None,
        "shield_frac": round(float(np.mean(rec["shield"])), 3) if rec.get("shield") else 0.0,
        "subgoal_frac": round(float(np.mean(rec["subgoal"])), 3) if rec.get("subgoal") else 0.0,
    }


# --------------------------------------------------------------------------
# orchestration
# --------------------------------------------------------------------------

def run_config(job):
    name, scens, seeds, outdir, latency = job
    srv = Servers(name, CONFIGS[name], outdir)
    out = []
    try:
        for scen in scens:
            for seed in seeds:
                t0 = time.time()
                m = run_episode(srv, scen, seed, latency,
                                traj_path=os.path.join(outdir, "traj", f"{name}__{scen}__{seed}.json"))
                m.update({"config": name, "scenario": scen, "seed": seed, "wall_s": round(time.time() - t0, 1)})
                with open(os.path.join(outdir, "results.jsonl"), "a") as f:
                    f.write(json.dumps(m) + "\n")
                print(f"[{name}] {scen} seed{seed}: reached={m['reached']} t={m['time']} "
                      f"min={m['min_dist']} contact={m['contact_s']}s succ={m['succ_rate']} ({m['wall_s']}s)",
                      flush=True)
                out.append(m)
    finally:
        srv.stop()
    return out


COLS = [("reached", "arrive"), ("time", "time"), ("min_dist", "min_d"), ("contact_s", "contact"),
        ("close_s", "<1m"), ("front_s", "front"), ("path_eff", "eff"), ("reverse_s", "rev"),
        ("w_flips", "flips"), ("ang_acc", "angacc"), ("succ_rate", "succ"), ("solve_ms", "ms")]


def agg(rows, key):
    vals = [r[key] for r in rows if r[key] is not None]
    if key == "reached":
        return f"{sum(1 for r in rows if r['reached'])}/{len(rows)}"
    if not vals:
        return "-"
    if key == "min_dist":
        return f"{min(vals):.2f}"
    return f"{np.mean(vals):.2f}" if isinstance(vals[0], float) else f"{np.mean(vals):.1f}"


def summary(outdir):
    rows = [json.loads(l) for l in open(os.path.join(outdir, "results.jsonl"))]
    cfgs = list(dict.fromkeys(r["config"] for r in rows))
    scens = list(dict.fromkeys(r["scenario"] for r in rows))
    lines = []
    hdr = f"{'config':<16}{'scenario':<10}" + "".join(f"{c[1]:>8}" for c in COLS)
    for sc in scens + ["ALL"]:
        lines.append(hdr if sc == scens[0] else "")
        for cf in cfgs:
            sel = [r for r in rows if r["config"] == cf and (sc == "ALL" or r["scenario"] == sc)]
            if sel:
                lines.append(f"{cf:<16}{sc:<10}" + "".join(f"{agg(sel, c[0]):>8}" for c in COLS))
    lines.append("")
    lines.append("min_d = worst case over runs; other columns = mean. contact/<1m/front/rev in seconds.")
    text = "\n".join(lines)
    with open(os.path.join(outdir, "summary.txt"), "w") as f:
        f.write(text + "\n")
    print(text)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--configs", nargs="+", default=list(CONFIGS))
    ap.add_argument("--scenarios", nargs="+", default=S.ALL)
    ap.add_argument("--seeds", nargs="+", type=int, default=[0])
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--latency", type=int, default=1, help="command delay in 0.1 s steps")
    ap.add_argument("--out", default=None)
    ap.add_argument("--summary", default=None, help="only print the table of an existing run dir")
    a = ap.parse_args()
    if a.summary:
        summary(a.summary)
        return
    outdir = a.out or os.path.join(PROJECT, "bench_out", time.strftime("%m%d_%H%M%S"))
    os.makedirs(os.path.join(outdir, "traj"), exist_ok=True)
    with open(os.path.join(outdir, "args.json"), "w") as f:
        json.dump({"args": vars(a), "configs": {c: CONFIGS[c] for c in a.configs}}, f, indent=1)
    print("output:", outdir, flush=True)
    jobs = [(c, a.scenarios, a.seeds, outdir, a.latency) for c in a.configs]
    with Pool(min(a.jobs, len(jobs))) as pool:
        pool.map(run_config, jobs, chunksize=1)
    summary(outdir)


if __name__ == "__main__":
    main()
