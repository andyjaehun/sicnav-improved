#!/usr/bin/env python3
"""
Side-by-side trajectory plots of two configs (tools/bench).

  python3 tools/bench/plot_compare.py bench_out/f1_fixed circle improved_ecbf \
      --scenarios headon front3 crossing overtake --out results/bench_compare.png
"""
import argparse
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenarios as S  # noqa: E402

COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("config_a")
    ap.add_argument("config_b")
    ap.add_argument("--scenarios", nargs="+", default=["headon", "front3", "crossing", "overtake"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    n = len(a.scenarios)
    fig, axes = plt.subplots(n, 2, figsize=(13, 3.1 * n), squeeze=False)
    for i, sc in enumerate(a.scenarios):
        for j, cfg in enumerate((a.config_a, a.config_b)):
            ax = axes[i][j]
            path = os.path.join(a.run, "traj", f"{cfg}__{sc}__{a.seed}.json")
            if not os.path.exists(path):
                ax.set_axis_off()
                continue
            r = json.load(open(path))
            R = r["robot"]
            H = r["humans"]
            kmin = min(range(len(r["dist"])), key=lambda k: r["dist"][k])
            for h in range(3):
                xs = [H[k][h][0] for k in range(len(H))]
                ys = [H[k][h][1] for k in range(len(H))]
                ax.plot(xs, ys, color=COLORS[h], lw=1.2, alpha=0.7)
                ax.plot(xs[kmin], ys[kmin], "o", color=COLORS[h], ms=5)
            ax.plot([p[0] for p in R], [p[1] for p in R], color="red", lw=2.5)
            ax.plot(R[kmin][0], R[kmin][1], "s", color="red", ms=6)
            ax.add_patch(plt.Circle((R[kmin][0], R[kmin][1]), 0.25, color="red", alpha=0.25))
            ax.plot(*S.START, "go", ms=8)
            ax.plot(*S.GOAL, "r*", ms=13)
            dmin = min(r["dist"])
            contact = sum(d < 0.5 for d in r["dist"]) * 0.1
            ax.set_title(f"{sc} | {cfg}: min dist {dmin:.2f} m, contact {contact:.1f} s",
                         color="crimson" if dmin < 0.5 else "black", fontsize=10)
            ax.set_xlim(133.5, 151.5)
            ax.set_ylim(-45.5, -35.5)
            ax.set_aspect("equal")
            ax.grid(alpha=0.3)
    fig.suptitle("red = robot (square = moment of minimum distance), lines = humans (dot = same moment)", fontsize=10)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print("saved", a.out)


if __name__ == "__main__":
    main()
