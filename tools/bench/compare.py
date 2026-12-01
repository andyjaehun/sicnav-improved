#!/usr/bin/env python3
"""
Compare benchmark configs across one or more run dirs (tools/bench).

  python3 tools/bench/compare.py bench_out/b5_canonfix bench_out/b7_subgoal [--configs a b ...]

BLIND = humans ignore the robot (safety), AWARE = humans avoid it (should not
make the robot timid). Later dirs override earlier ones for the same
(config, scenario, seed).
"""
import argparse
import json
import os

import numpy as np

BLIND = ["static", "headon", "front3", "crossing", "overtake", "cross2", "wander", "rand"]
AWARE = ["headon_aware", "front3_aware", "crossing_aware", "wander_aware", "rand_aware"]


def load(dirs):
    rows = {}
    for d in dirs:
        for line in open(os.path.join(d, "results.jsonl")):
            r = json.loads(line)
            rows[(r["config"], r["scenario"], r["seed"])] = r
    return list(rows.values())


def mean(L, k):
    v = [r[k] for r in L if r.get(k) is not None]
    return float(np.mean(v)) if v else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--configs", nargs="*")
    ap.add_argument("--per-scenario", action="store_true")
    a = ap.parse_args()
    rows = load(a.dirs)
    cfgs = a.configs or list(dict.fromkeys(r["config"] for r in rows))
    print(f"{'':<18}{'---------------- BLIND (humans ignore robot) ----------------':<64}{'------ AWARE ------'}")
    print(f"{'config':<18}{'contact':>8}{'cont_s':>7}{'min_d':>7}{'mean_d':>7}{'arrive':>7}{'time':>6}{'rev_s':>6}"
          f"{'flips':>6}{'succ':>6}{'ms':>6}{'shld':>6} |{'contact':>8}{'min_d':>7}{'time':>6}")
    for c in cfgs:
        b = [r for r in rows if r["config"] == c and r["scenario"] in BLIND]
        w = [r for r in rows if r["config"] == c and r["scenario"] in AWARE]
        if not b:
            continue
        line = (f"{c:<18}{sum(r['contact_s'] > 0 for r in b):>5}/{len(b):<2}{mean(b, 'contact_s'):>7.2f}"
                f"{min(r['min_dist'] for r in b):>7.2f}{mean(b, 'min_dist'):>7.2f}"
                f"{sum(r['reached'] for r in b):>5}/{len(b):<1}{mean(b, 'time'):>6.1f}{mean(b, 'reverse_s'):>6.1f}"
                f"{mean(b, 'w_flips'):>6.1f}{mean(b, 'succ_rate'):>6.2f}{mean(b, 'solve_ms'):>6.0f}{mean(b, 'shield_frac'):>6.2f} |")
        if w:
            line += (f"{sum(r['contact_s'] > 0 for r in w):>5}/{len(w):<2}{min(r['min_dist'] for r in w):>7.2f}"
                     f"{mean(w, 'time'):>6.1f}")
        print(line)
    if a.per_scenario:
        print()
        scens = [s for s in BLIND + AWARE if any(r["scenario"] == s for r in rows)]
        print(f"{'min_dist':<18}" + "".join(f"{s[:9]:>10}" for s in scens))
        for c in cfgs:
            vals = []
            for s in scens:
                sel = [r["min_dist"] for r in rows if r["config"] == c and r["scenario"] == s]
                vals.append(f"{min(sel):>10.2f}" if sel else f"{'-':>10}")
            print(f"{c:<18}" + "".join(vals))
    print("\ncontact = runs with centre distance < 0.5 m; cont_s/rev_s = mean seconds; min_d = worst; ms = mean solve time")


if __name__ == "__main__":
    main()
