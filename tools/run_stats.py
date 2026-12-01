#!/usr/bin/env python3
"""
Safety summary of a record_run.py recording with any number of humans
(e.g. a multi-lap crowd run).

  python3 tools/run_stats.py RUN.json [--start-sim-time 60]

Centre distance robot-human: contact < 0.5 m (r_robot 0.25 + r_human 0.25),
personal space < 1.0 m. Also reports laps (goal / start visits).
"""
import argparse
import json
import math

START = (136.52, -41.70)
GOAL = (150.2, -39.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--start-sim-time", type=float, default=60.0)
    a = ap.parse_args()
    fr = [f for f in json.load(open(a.run))["frames"] if f["sim_time"] >= a.start_sim_time]
    if not fr:
        print("no frames after start")
        return
    dt = (fr[-1]["sim_time"] - fr[0]["sim_time"]) / max(1, len(fr) - 1)
    dmin_t, close, contact, path = [], 0.0, 0.0, 0.0
    per_h = {}
    visits, at = [], None
    prev = None
    for f in fr:
        r = f["robot"]
        ds = {h["id"]: math.hypot(h["x"] - r["x"], h["y"] - r["y"]) for h in f["humans"]}
        d = min(ds.values())
        dmin_t.append((d, f["sim_time"]))
        for k, v in ds.items():
            per_h[k] = min(per_h.get(k, 9e9), v)
        close += dt * (d < 1.0)
        contact += dt * (d < 0.5)
        if prev:
            path += math.hypot(r["x"] - prev[0], r["y"] - prev[1])
        prev = (r["x"], r["y"])
        where = "goal" if math.hypot(r["x"] - GOAL[0], r["y"] - GOAL[1]) < 0.5 else (
            "start" if math.hypot(r["x"] - START[0], r["y"] - START[1]) < 0.5 else None)
        if where and where != at:
            visits.append((where, round(f["sim_time"] - a.start_sim_time, 1)))
        if where:
            at = where
    d, t = min(dmin_t)
    T = fr[-1]["sim_time"] - fr[0]["sim_time"]
    print(f"duration          : {T:.1f} s (sim), {len(fr)} frames, {len(fr[0]['humans'])} humans")
    print(f"robot path        : {path:.1f} m")
    print(f"goal/start visits : {visits}")
    print(f"min distance      : {d:.2f} m (at t={t - a.start_sim_time:.1f} s)")
    print(f"time < 1.0 m      : {close:.1f} s ({100 * close / T:.1f} %)")
    print(f"contact (< 0.5 m) : {contact:.1f} s")
    print("closest approach per human: " + ", ".join(f"{k}:{v:.2f}" for k, v in sorted(per_h.items())))


if __name__ == "__main__":
    main()
