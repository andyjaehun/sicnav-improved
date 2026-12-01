#!/usr/bin/env python3
"""
record_run.py 결과 분석.

  python3 tools/analyze_run.py RUN.json [--plot OUT.png]

지표
  - 도착 여부 / 시간, 경로 길이
  - 보행자와 최소 거리 (중심 간 거리; 로봇 r=0.25 + 사람 r=0.25 → 0.5 m 미만이면 접촉)
  - 직선 경로에서 최대 이탈
  - 반사실(counterfactual) 직진: 같은 출발 시각, 같은 평균 속도로 출발점→목표 직선을
    갔다면 보행자와 최소 거리. 보행자가 로봇에 반응하지 않을 때(CROWD_REACTIVE=0)만
    보행자 궤적이 동일하므로 의미 있음.
"""

import argparse
import json
import math

import numpy as np

CONTACT = 0.5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--plot")
    args = ap.parse_args()

    d = json.load(open(args.run))
    frames = d["frames"]
    gx, gy = d["goal"]
    t = np.array([f["sim_time"] for f in frames])
    R = np.array([[f["robot"]["x"], f["robot"]["y"]] for f in frames])
    ids = sorted({h["id"] for f in frames for h in f["humans"]})
    H = {i: np.full((len(frames), 2), np.nan) for i in ids}
    for k, f in enumerate(frames):
        for h in f["humans"]:
            H[h["id"]][k] = (h["x"], h["y"])

    # robot start = first frame where it begins to move
    disp = np.linalg.norm(R - R[0], axis=1)
    k0 = int(np.argmax(disp > 0.05)) if np.any(disp > 0.05) else 0
    k0 = max(k0 - 1, 0)
    goal_d = np.hypot(gx - R[:, 0], gy - R[:, 1])
    reached = np.where(goal_d < 0.3)[0]
    k1 = int(reached[0]) if len(reached) else len(frames) - 1

    seg = slice(k0, k1 + 1)
    path_len = float(np.sum(np.linalg.norm(np.diff(R[seg], axis=0), axis=1)))
    dur = float(t[k1] - t[k0])
    v_avg = path_len / dur if dur > 0 else 0.0

    # distance to humans along actual path
    def min_dist(P, ks):
        best = (np.inf, None, None)
        for i in ids:
            dd = np.linalg.norm(H[i][ks] - P, axis=1)
            j = int(np.nanargmin(dd))
            if dd[j] < best[0]:
                best = (float(dd[j]), i, float(t[ks][j]))
        return best

    ks = np.arange(k0, k1 + 1)
    actual = min_dist(R[ks], ks)

    # lateral deviation from straight start->goal line
    s = R[k0]
    u = np.array([gx, gy]) - s
    L = np.linalg.norm(u)
    u /= L
    n = np.array([-u[1], u[0]])
    lat = (R[ks] - s) @ n
    max_dev = float(lat[np.argmax(np.abs(lat))])

    # counterfactual straight line at the same average speed, same start time
    tt = t[ks] - t[k0]
    prog = np.clip(v_avg * tt, 0, L)
    P_cf = s + np.outer(prog, u)
    cf = min_dist(P_cf, ks)

    # time spent within 1.0 m
    close_actual = float(np.sum(np.min(np.stack([np.linalg.norm(H[i][ks] - R[ks], axis=1) for i in ids]), axis=0) < 1.0) * 0.1)
    close_cf = float(np.sum(np.min(np.stack([np.linalg.norm(H[i][ks] - P_cf, axis=1) for i in ids]), axis=0) < 1.0) * 0.1)

    print(f"run           : {args.run}")
    print(f"reached goal  : {bool(len(reached))}  time {dur:.1f} s  path {path_len:.2f} m (straight {L:.2f} m)  avg v {v_avg:.2f} m/s")
    print(f"max deviation : {max_dev:+.2f} m from straight line (+ = left)")
    print(f"SICNav        : min dist {actual[0]:.2f} m (agent{actual[1]} @ t={actual[2]:.1f})  "
          f"time <1.0 m: {close_actual:.1f} s  contact(<{CONTACT} m): {'YES' if actual[0] < CONTACT else 'no'}")
    print(f"straight (cf) : min dist {cf[0]:.2f} m (agent{cf[1]} @ t={cf[2]:.1f})  "
          f"time <1.0 m: {close_cf:.1f} s  contact(<{CONTACT} m): {'YES' if cf[0] < CONTACT else 'no'}")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 5))
        for i in ids:
            ax.plot(H[i][ks, 0], H[i][ks, 1], "-", lw=1, alpha=0.6, label=f"agent{i}")
        ax.plot(P_cf[:, 0], P_cf[:, 1], "k--", lw=1, label="straight (no avoidance)")
        ax.plot(R[ks, 0], R[ks, 1], "r-", lw=2.5, label="robot (SICNav)")
        ax.plot(*R[k0], "go", ms=8, label="start")
        ax.plot(gx, gy, "r*", ms=14, label="goal")
        ax.set_aspect("equal")
        ax.legend(fontsize=8, loc="best")
        ax.set_title(f"min dist SICNav {actual[0]:.2f} m vs straight {cf[0]:.2f} m")
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print(f"plot          : {args.plot}")


if __name__ == "__main__":
    main()
