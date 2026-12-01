#!/usr/bin/env python3
"""Probe JMID predictions for simple synthetic histories (tools/bench).
Starts one JMID worker and prints how far each human is predicted to move."""
import json, math, os, subprocess, sys, time, signal
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import bench as B

SOCK = "/tmp/bench_jmid_probe.sock"
e = dict(os.environ, SICNAV_JMID_SOCK=SOCK, OMP_NUM_THREADS="4")
if os.path.exists(SOCK): os.remove(SOCK)
p = subprocess.Popen(["bash", "-c", f"source ~/sicnav/env.sh >/dev/null 2>&1; cd '{B.REPO}'; exec python -u sicnav_bridge/jmid_worker.py"],
                     env=e, stdout=open("/tmp/probe_jmid.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
while not os.path.exists(SOCK): time.sleep(1)

def hist(humans_fn, robot_fn, t0=100.0):
    frames = []
    for k in range(6):
        t = t0 - 0.25 * (5 - k)
        hs = humans_fn(t - t0)
        rx, ry = robot_fn(t - t0)
        frames.append({"time": round(t, 3) + 1e-6, "humans": [{"jmid_id": j, "rmf_id": 11 + j, "x": hs[j][0], "y": hs[j][1]} for j in range(3)],
                       "robot": {"x": rx, "y": ry, "yaw": 0.0}})
    return {"dt": 0.25, "num_frames": 6, "num_humans": 3, "rmf_ids": [11, 12, 13], "id_mapping": {"11": 0, "12": 1, "13": 2}, "frames": frames}

def run(name, humans_fn, robot_fn, rotate=None, canon=False):
    out = []; out_err = []
    for seed in range(3):
        r = B.call(SOCK, {"cmd": "predict", "seed": seed, "rotate": rotate, "canon": canon, "history": hist(humans_fn, robot_fn)})
        import numpy as np
        f = np.array(r["forecast"])        # 3 x 15 x 9 x 2 (t0 + 8 steps)
        h0 = f[0]                           # human 0 samples
        disp = np.linalg.norm(h0[:, -1] - h0[:, 0], axis=1)   # 2 s displacement per sample
        true_end = np.array(humans_fn(2.0)[0]); err = np.linalg.norm(h0[:, -1] - true_end, axis=1).mean()
        out_err.append(err)
        step1 = np.linalg.norm(h0[:, 1] - h0[:, 0], axis=1) / 0.25
        out.append((disp.mean(), disp.min(), disp.max(), step1.mean()))
    d = [o[0] for o in out]
    print(f"{name:<44} 2s disp mean {sum(d)/len(d):.2f} m (expect 1.40)  min {min(o[1] for o in out):.2f} max {max(o[2] for o in out):.2f}  first-step speed {sum(o[3] for o in out)/3:.2f} m/s  FDE {sum(out_err)/len(out_err):.2f} m")

X0, Y0 = 144.0, -40.3
walk = lambda dx, dy, ox=X0, oy=Y0: (lambda t: [(ox + dx * t, oy + dy * t), (140.0, -47.0), (147.0, -33.5)])
try:
    import math as _m
    for deg in range(0, 360, 45):
        ux, uy = _m.cos(_m.radians(deg)), _m.sin(_m.radians(deg))
        hum = lambda t, ux=ux, uy=uy: [(X0 + 0.7 * ux * t, Y0 + 0.7 * uy * t), (X0 - 3, Y0 + 2), (X0 + 2, Y0 - 3)]
        rob = lambda t, ux=ux, uy=uy: (X0 + 4.0 * ux, Y0 + 4.0 * uy)
        run(f"heading {deg:3d}, raw  ", hum, rob)
        run(f"heading {deg:3d}, canon", hum, rob, canon=True)
finally:
    os.killpg(p.pid, signal.SIGTERM)
