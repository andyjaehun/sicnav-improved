#!/usr/bin/env python3
"""
Compare two square-world recordings (record_compare.sh WORLD=square):
writes a text summary and a top-down path figure.

  python3 tools/square_compare.py [results/compare/square | results/compare/figure8]
    -> <world>_compare.txt, <world>_compare.png  (in the same folder; world = folder name)

Human ids 1..5 = h1..h5 of tools/make_square_world.py (order of the agent groups):
h1-h3 avoid the robot (aware), h4-h5 ignore it (blind).
Distances are centre to centre; contact = < 0.5 m (robot 0.25 + human 0.25 assumed).
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
import numpy as np  # noqa: E402

for f in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"):
    if os.path.exists(f):
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False

D_CONTACT, D_CLOSE, V_FREEZE, V_REV = 0.5, 1.0, 0.05, -0.02
D_RELEASE = 0.55    # a contact ends only after moving beyond this (no 0.499/0.501 flicker)
START_T = 60.0      # robot released at sim time 60 s
H = 3.0
WORLDS = {
    "square": dict(
        title="사각형 실험 비교: 기존 SICNav vs 개선 SICNav",
        env="환경: 흰 바닥, 6 m x 6 m 사각형 경로를 반시계 방향으로 3바퀴 (꼭짓점 (+-3, +-3))",
        suptitle="사각형 경로 3바퀴, 사람 5명 (위에서 본 로봇 경로)",
        human={1: ("h1", "피함", "아래 변 횡단"), 2: ("h2", "피함", "오른쪽 변 횡단"), 3: ("h3", "피함", "왼쪽 변 횡단"),
               4: ("h4", "무시", "위쪽 변 왕복"), 5: ("h5", "무시", "둘레 배회")},
        lim=(-5.2, 5.2, -5.2, 5.2)),
    "figure8": dict(
        title="8자 경로 실험 비교: 기존 SICNav vs 개선 SICNav",
        env="환경: 흰 바닥, 반지름 2.5 m 원 두 개(중심 (+-2.5, 0))로 된 8자 경로 3바퀴 (교차점 (0, 0))",
        suptitle="8자 경로 3바퀴, 사람 5명 (위에서 본 로봇 경로)",
        human={1: ("h1", "피함", "교차점 남북 횡단"), 2: ("h2", "피함", "오른쪽 원 횡단"), 3: ("h3", "피함", "왼쪽 원 횡단"),
               4: ("h4", "무시", "오른쪽 원 위 배회"), 5: ("h5", "무시", "왼쪽 원+교차점 배회")},
        lim=(-6.0, 6.0, -3.8, 3.8)),
    "infinite": dict(
        title="8자(infinite) 경로 실험 비교: 기존 SICNav vs 개선 SICNav",
        env="환경: 흰 바닥, 반지름 2.5 m 원 두 개(중심 (+-2.5, 0))로 된 8자 경로 3바퀴 (교차점 (0, 0)에서 출발)",
        suptitle="8자(infinite) 경로 3바퀴, 사람 5명 (위에서 본 로봇 경로)",
        human={1: ("h1", "피함", "오른쪽 원 남북 횡단"), 2: ("h2", "피함", "왼쪽 원 남북 횡단"), 3: ("h3", "피함", "8자 전체 동서 횡단"),
               4: ("h4", "무시", "오른쪽 원 위쪽 배회"), 5: ("h5", "무시", "왼쪽 원 아래쪽 배회")},
        lim=(-6.5, 6.5, -3.8, 3.8)),
    "crowd10": dict(
        title="crowd10 실험 비교 (공항 터미널): 기존 SICNav vs 개선 SICNav",
        env="환경: 공항 터미널, (136.5, -41.7) <-> (150.2, -39.1) 약 14 m 직선 경로를 3회 왕복",
        suptitle="crowd10: 공항 터미널 3회 왕복, 사람 10명 (위에서 본 로봇 경로)",
        crowd="사람 10명 (0.7 m/s, 무작위 목표 + 멈춤): 로봇을 피함 8명(a-h), 무시 2명(i, j: 로봇 경로를 따라 왕복)",
        laps="3회 왕복",
        human={12: ("a", "피함", "남->북 횡단"), 13: ("b", "피함", "북->남 횡단"), 14: ("c", "피함", "경로 위/근처 배회"),
               15: ("d", "피함", "경로 위/근처 배회"), 16: ("e", "피함", "경로 <-> 북쪽"), 17: ("f", "피함", "느린 횡단, 긴 정지"),
               18: ("g", "피함", "느린 횡단, 긴 정지"), 19: ("h", "피함", "남쪽 <-> 경로"),
               20: ("i", "무시", "경로를 따라 왕복"), 21: ("j", "무시", "경로를 따라 왕복")},
        lim=(134.5, 152.5, -46.5, -34.5),
        notes=["- 주의: 기존 SICNav 녹화는 3회 왕복을 끝내지 못하고 2.5회(마지막 복귀 전)에서",
               "  녹화 한도(약 383 s)로 끝남. 개선 SICNav는 269 s 안에 3회 왕복을 모두 마침.",
               "  주행 시간/거리는 이 차이를 감안해서 볼 것.",
               "- 기존 SICNav의 큰 접촉은 로봇을 무시하는 두 사람(i, j)."]),
    "circle": dict(
        title="원형 경로 실험 비교: 기존 SICNav vs 개선 SICNav",
        env="환경: 흰 바닥, 반지름 3 m 원형 경로를 반시계 방향으로 3바퀴 (출발 (0, -3))",
        suptitle="원형 경로 3바퀴, 사람 5명 (위에서 본 로봇 경로)",
        human={1: ("h1", "피함", "남북 횡단"), 2: ("h2", "피함", "동서 횡단"), 3: ("h3", "피함", "대각선 횡단"),
               4: ("h4", "무시", "원 위 배회 (오른쪽)"), 5: ("h5", "무시", "원 위 배회 (왼쪽)")},
        lim=(-5.0, 5.0, -5.0, 5.0)),
}
WORLD = "square"
HUMAN = WORLDS[WORLD]["human"]
LABEL = {"original": "기존 SICNav", "improved": "개선 SICNav"}


def load(path):
    fr = [f for f in json.load(open(path))["frames"] if f["sim_time"] >= START_T]
    t = np.array([f["sim_time"] - START_T for f in fr])
    R = np.array([[f["robot"]["x"], f["robot"]["y"], f["robot"].get("v", 0.0)] for f in fr])
    ids = sorted(h["id"] for h in fr[0]["humans"])
    Hs = {i: np.array([[h["x"], h["y"]] for f in fr for h in f["humans"] if h["id"] == i]) for i in ids}
    return t, R, Hs


def count_events(d):
    """Contact events with hysteresis: enter < D_CONTACT, leave > D_RELEASE."""
    n, inside = 0, False
    for x in d:
        if not inside and x < D_CONTACT:
            n, inside = n + 1, True
        elif inside and x > D_RELEASE:
            inside = False
    return n


def metrics(t, R, Hs):
    dt = np.median(np.diff(t))
    d_all = np.array([[math.hypot(Hs[i][k, 0] - R[k, 0], Hs[i][k, 1] - R[k, 1]) for i in Hs] for k in range(len(t))])
    d = d_all.min(axis=1)
    inside = d < D_CONTACT
    events = count_events(d)
    v = R[:, 2]
    frz = np.abs(v) < V_FREEZE
    run = best = 0
    for x in frz:
        run = run + 1 if x else 0
        best = max(best, run)
    kmin = int(np.argmin(d))
    who = list(Hs)[int(np.argmin(d_all[kmin]))]
    per = {i: float(d_all[:, j].min()) for j, i in enumerate(Hs)}
    cont_by = {i: count_events(d_all[:, j]) for j, i in enumerate(Hs)}
    path = float(np.sum(np.hypot(np.diff(R[:, 0]), np.diff(R[:, 1]))))
    return dict(T=float(t[-1]), path=path, events=events, contact_s=float(inside.sum() * dt),
                close_s=float((d < D_CLOSE).sum() * dt), close_pct=100 * float((d < D_CLOSE).mean()),
                dmin=float(d[kmin]), dmin_t=float(t[kmin]), dmin_who=who, mean_speed=path / float(t[-1]),
                freeze_s=float(frz.sum() * dt), freeze_max=best * dt, rev_s=float((v < V_REV).sum() * dt),
                per=per, cont_by=cont_by, d=d, kmin=kmin)


def main():
    global WORLD, HUMAN
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", nargs="?", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results/compare/square"))
    ap.add_argument("--world", help="world name if the folder is not named after it (e.g. square)")
    ap.add_argument("--blind", type=int, help="square only: number of humans ignoring the robot (SQUARE_BLIND)")
    a = ap.parse_args()
    folder = a.folder
    WORLD = a.world or os.path.basename(os.path.normpath(folder))
    if WORLD not in WORLDS:
        sys.exit(f"unknown world {WORLD} (expected one of {list(WORLDS)}; use --world)")
    W = dict(WORLDS[WORLD])
    HUMAN = dict(W["human"])
    if WORLD == "square" and a.blind is not None and a.blind != 2:
        blind = ["h4", "h5", "h1", "h2", "h3"][:a.blind]
        HUMAN = {i: (n, "무시" if n in blind else "피함", d) for i, (n, _, d) in HUMAN.items()}
        n_aw = 5 - a.blind
        aw = [HUMAN[i][0] for i in sorted(HUMAN) if HUMAN[i][1] == "피함"]
        bl = [HUMAN[i][0] for i in sorted(HUMAN) if HUMAN[i][1] == "무시"]
        W["crowd"] = (f"사람 5명 (0.7 m/s, 무작위 목표 + 멈춤): 로봇을 피함 {n_aw}명({', '.join(aw) or '-'}), "
                      f"무시 {a.blind}명({', '.join(bl) or '-'})")
        W["title"] = f"사각형 실험 비교 (로봇 무시 {a.blind}명 / 5명): 기존 SICNav vs 개선 SICNav"
        W["suptitle"] = f"사각형 경로 3바퀴, 사람 5명 중 {a.blind}명이 로봇 무시 (위에서 본 로봇 경로)"
        W["custom"] = True
    runs = {k: load(os.path.join(folder, f"{WORLD}_{k}_run.json")) for k in ("original", "improved")}
    M = {k: metrics(*v) for k, v in runs.items()}

    # ---------------------------------------------------------------- text
    o, n = M["original"], M["improved"]
    rows = [
        (f"주행 시간 ({W.get('laps', '3바퀴')})", f"{o['T']:.1f} s", f"{n['T']:.1f} s"),
        ("주행 거리", f"{o['path']:.1f} m", f"{n['path']:.1f} m"),
        ("평균 속도", f"{o['mean_speed']:.2f} m/s", f"{n['mean_speed']:.2f} m/s"),
        ("접촉 횟수 (< 0.5 m 진입)", f"{o['events']} 회", f"{n['events']} 회"),
        ("접촉 시간", f"{o['contact_s']:.1f} s", f"{n['contact_s']:.1f} s"),
        ("최소 거리", f"{o['dmin']:.2f} m ({HUMAN[o['dmin_who']][0]}, {o['dmin_t']:.0f} s)",
         f"{n['dmin']:.2f} m ({HUMAN[n['dmin_who']][0]}, {n['dmin_t']:.0f} s)"),
        ("1 m 이내 근접 시간", f"{o['close_s']:.1f} s ({o['close_pct']:.1f} %)", f"{n['close_s']:.1f} s ({n['close_pct']:.1f} %)"),
        ("정지 시간 (|v| < 0.05)", f"{o['freeze_s']:.1f} s (최장 {o['freeze_max']:.1f} s)", f"{n['freeze_s']:.1f} s (최장 {n['freeze_max']:.1f} s)"),
        ("후진 시간 (v < -0.02)", f"{o['rev_s']:.1f} s", f"{n['rev_s']:.1f} s"),
    ]
    w0 = 26
    lines = [W["title"],
             "=" * 70,
             W["env"],
             W.get("crowd", "사람 5명 (0.7 m/s, 무작위 목표 + 멈춤): 로봇을 피함 3명(h1-h3), 무시 2명(h4-h5)"),
             "거리는 중심 간 거리. 접촉 = 0.5 m 미만 (로봇 0.25 + 사람 0.25 가정),",
             "  한 번의 접촉은 0.55 m 이상 멀어질 때까지 1회로 셈 (경계 0.5 m 근처의 들쭉날쭉 제외)",
             "각 1회 실행. 사람의 움직임은 무작위라 두 실행의 장면은 같지 않음",
             "",
             f"{'지표':<{w0}}{'기존 SICNav':<28}{'개선 SICNav'}",
             "-" * 70]
    lines += [f"{a:<{w0}}{b:<28}{c}" for a, b, c in rows]
    lines += ["", "사람별 최소 거리 / 접촉 횟수", "-" * 70,
              f"{'사람':<26}{'기존 SICNav':<28}{'개선 SICNav'}"]
    for i in sorted(o["per"]):
        nm, kind, desc = HUMAN.get(i, (str(i), "?", ""))
        lines.append(f"{nm + ' (' + kind + ', ' + desc + ')':<26}{o['per'][i]:.2f} m / {o['cont_by'][i]}회{'':<14}{n['per'][i]:.2f} m / {n['cont_by'][i]}회")
    if W.get("notes"):
        lines += ["", "참고"] + W["notes"]
    if WORLD == "square" and not W.get("custom"):
        lines += ["", "참고",
                  "- 두 버전 모두 꼭짓점에서 회전 대신 후진하는 구간이 많음 (SICNav MPC의 후진 속도 한계가",
                  "  전진과 같은 0.5 m/s이고 후진에 벌점이 없음). 개선 버전이 느린 이유의 일부.",
                  "- 개선 버전의 남은 접촉 1회는 로봇을 무시하는 사람(h5)."]
    txt = "\n".join(lines) + "\n"
    open(os.path.join(folder, f"{WORLD}_compare.txt"), "w").write(txt)
    print(txt)

    # ---------------------------------------------------------------- figure
    fig = plt.figure(figsize=(14, 10))
    gs = fig.add_gridspec(2, 2, height_ratios=[3, 1.3])
    for col, k in enumerate(("original", "improved")):
        t, R, Hs = runs[k]
        m = M[k]
        ax = fig.add_subplot(gs[0, col])
        if WORLD == "crowd10":
            ax.plot([136.5, 150.2], [-41.7, -39.1], color="0.6", lw=6, alpha=0.35, zorder=0)
        elif WORLD == "circle":
            a = np.linspace(0, 2 * np.pi, 200)
            ax.plot(3.0 * np.cos(a), 3.0 * np.sin(a), color="0.6", lw=6, alpha=0.35, zorder=0)
        elif WORLD in ("figure8", "infinite"):
            a = np.linspace(0, 2 * np.pi, 200)
            for cx in (-2.5, 2.5):
                ax.plot(cx + 2.5 * np.cos(a), 2.5 * np.sin(a), color="0.6", lw=6, alpha=0.35, zorder=0)
        else:
            ax.plot([-H, H, H, -H, -H], [-H, -H, H, H, -H], color="0.6", lw=6, alpha=0.35, zorder=0)
        for i, P in Hs.items():
            blind = HUMAN.get(i, ("", ""))[1] == "무시"
            ax.plot(P[:, 0], P[:, 1], color="#e377c2" if blind else "#2ca02c", lw=0.8, alpha=0.45, zorder=1)
        pts = R[:, :2].reshape(-1, 1, 2)
        seg = np.concatenate([pts[:-1], pts[1:]], axis=1)
        lc = LineCollection(seg, cmap="viridis", linewidths=2.2, zorder=3)
        lc.set_array(t[:-1])
        ax.add_collection(lc)
        rev = R[:, 2] < V_REV
        ax.scatter(R[rev, 0], R[rev, 1], s=6, color="orange", zorder=4, label="후진 구간")
        inside = m["d"] < D_CONTACT
        ax.scatter(R[inside, 0], R[inside, 1], s=60, marker="x", color="red", lw=2, zorder=5, label="접촉 (< 0.5 m)")
        km = m["kmin"]
        ax.add_patch(plt.Circle((R[km, 0], R[km, 1]), 0.25, color="red", fill=False, lw=1.5, zorder=6))
        ax.plot(R[0, 0], R[0, 1], "ks", ms=8, zorder=6)
        ax.set_xlim(*W["lim"][:2]); ax.set_ylim(*W["lim"][2:]); ax.set_aspect("equal"); ax.grid(alpha=0.25)
        ax.set_title(f"{LABEL[k]}: 접촉 {m['events']}회, 최소 {m['dmin']:.2f} m, 1 m 이내 {m['close_pct']:.0f}%, "
                     f"후진 {m['rev_s']:.0f} s", fontsize=11, color="crimson" if m["events"] else "black")
        ax.plot([], [], color="#2ca02c", label="사람 (로봇 피함)"); ax.plot([], [], color="#e377c2", label="사람 (로봇 무시)")
        ax.legend(fontsize=8, loc="upper right")
        cb = fig.colorbar(lc, ax=ax, fraction=0.035, pad=0.02); cb.set_label("로봇 경과 시간 (s)")
    ax = fig.add_subplot(gs[1, :])
    for k, c in (("original", "#d62728"), ("improved", "#1f77b4")):
        ax.plot(runs[k][0], M[k]["d"], color=c, lw=1.3, label=LABEL[k])
    ax.axhline(D_CONTACT, color="k", ls="--", lw=1); ax.text(2, D_CONTACT + 0.05, "접촉 0.5 m", fontsize=9)
    ax.axhline(D_CLOSE, color="0.5", ls=":", lw=1); ax.text(2, D_CLOSE + 0.05, "1 m", fontsize=9, color="0.4")
    ax.set_ylim(0, 4); ax.set_xlabel("시간 (s)"); ax.set_ylabel("가장 가까운 사람까지 (m)")
    ax.set_title("시간에 따른 사람과의 최소 거리"); ax.grid(alpha=0.3); ax.legend(fontsize=9, loc="upper right")
    fig.suptitle(W["suptitle"], fontsize=14)
    fig.tight_layout()
    out = os.path.join(folder, f"{WORLD}_compare.png")
    fig.savefig(out, dpi=120)
    print("saved", out)


if __name__ == "__main__":
    main()
