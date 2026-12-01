#!/usr/bin/env python3
"""
Figures for docs/notion_subpage_algorithm.md (algorithm details page).
All numbers come from runs/probes made on 2026-11-22..24 (bench_out/, probe_jmid.py).

  python3 tools/make_doc_figs.py        # -> docs/figs/*.png
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Circle, Ellipse, FancyArrowPatch  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, "bench"))
import scenarios as S  # noqa: E402

OUT = os.path.join(PROJECT, "docs", "figs")
os.makedirs(OUT, exist_ok=True)
for f in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"):
    if os.path.exists(f):
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False

C_OLD, C_NEW, C_HUM, C_GRAY = "#d62728", "#1f77b4", "#2ca02c", "#7f7f7f"
B = os.path.join(PROJECT, "bench_out")


def proj(x, y):
    """(along the robot path, left of it) from START."""
    return ((x - S.START[0]) * S.U[0] + (y - S.START[1]) * S.U[1],
            (x - S.START[0]) * S.N[0] + (y - S.START[1]) * S.N[1])


def save(fig, name):
    p = os.path.join(OUT, name)
    fig.savefig(p, dpi=130, bbox_inches="tight")
    plt.close(fig)
    print("saved", p)


# --------------------------------------------------------------------------
def fig_pipeline():
    fig, axes = plt.subplots(2, 1, figsize=(12, 5.2))
    rows = [
        ("기존 SICNav", [("사람 상태\n(3명)", "w"), ("JMID 예측\n(2초)", "w"), ("SICNav MPC\n(1초 시야)", "w"), ("로봇 명령\n(v, ω)", "w")]),
        ("개선 SICNav", [("사람 상태\n(전원)", "w"), ("JMID 예측\n+ ① 회전 정규화", "c"), ("② 장기 서브골\n(6초 시야)", "c"),
                         ("SICNav MPC\n(1초 시야)", "w"), ("③ 안전 실드\n(+ 도착 보조)", "c"), ("로봇 명령\n(v, ω)", "w")]),
    ]
    for ax, (title, boxes) in zip(axes, rows):
        ax.set_xlim(0, 12); ax.set_ylim(0, 2); ax.axis("off")
        ax.text(0.05, 1.75, title, fontsize=13, weight="bold")
        n = len(boxes); w = 1.55; gap = (11.6 - n * w) / (n - 1)
        for i, (txt, kind) in enumerate(boxes):
            x = 0.2 + i * (w + gap)
            fc = "#dbeafe" if kind == "c" else "#f2f2f2"
            ec = C_NEW if kind == "c" else C_GRAY
            ax.add_patch(FancyBboxPatch((x, 0.45), w, 0.95, boxstyle="round,pad=0.05", fc=fc, ec=ec, lw=2 if kind == "c" else 1))
            ax.text(x + w / 2, 0.92, txt, ha="center", va="center", fontsize=10)
            if i < n - 1:
                ax.annotate("", xy=(x + w + gap - 0.05, 0.92), xytext=(x + w + 0.05, 0.92),
                            arrowprops=dict(arrowstyle="->", color="k"))
    axes[1].text(0.2, 0.08, "파란 상자 = 새로 추가/수정한 부분.  SICNav MPC(ORCA-KKT) 자체는 그대로 유지", fontsize=10, color=C_NEW)
    save(fig, "fig1_pipeline.png")


# --------------------------------------------------------------------------
def fig_jmid_heading():
    # probe_jmid.py results (2026-11-22): walker 0.7 m/s, robot 4 m ahead, true 2 s displacement 1.40 m
    deg = np.arange(0, 360, 30)
    raw = np.array([0.21, 0.25, 0.57, 1.46, 0.47, 0.17, 0.03, 0.10, 0.37, 1.14, 0.70, 0.32])
    canon = np.full(12, 1.46)
    fig = plt.figure(figsize=(12, 4.6))
    ax = fig.add_subplot(1, 2, 1)
    xs = np.arange(12)
    ax.bar(xs - 0.2, raw, 0.4, color=C_OLD, label="기존 JMID")
    ax.bar(xs + 0.2, canon, 0.4, color=C_NEW, label="회전 정규화 후")
    ax.axhline(1.40, color="k", ls="--", lw=1); ax.text(11.6, 1.43, "실제 1.40 m", ha="right", fontsize=9)
    ax.set_xticks(xs); ax.set_xticklabels([f"{d}°" for d in deg], fontsize=9)
    ax.set_xlabel("사람의 진행 방향 (90° = +y)"); ax.set_ylabel("예측된 2초 이동 거리 (m)")
    ax.set_title("로봇 근처(4 m)에서 걷는 사람(0.7 m/s)의 예측 이동 거리")
    ax.annotate("우리 공항 경로의\n정면 보행자 (180°)\n→ 0.03 m: '멈춘다'", xy=(6 - 0.2, 0.05), xytext=(6.6, 0.85),
                arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=2, fontsize=9)
    ax2 = fig.add_subplot(1, 2, 2, projection="polar")
    th = np.radians(np.append(deg, 360)); ax2.plot(th, np.append(raw, raw[0]) / 1.40 * 100, color=C_OLD, lw=2, label="기존")
    ax2.plot(th, np.append(canon, canon[0]) / 1.40 * 100, color=C_NEW, lw=2, label="정규화 후")
    ax2.set_title("진행 방향별 예측 이동 / 실제 (%)", pad=14)
    ax2.set_rlim(0, 115); ax2.legend(loc="lower left", bbox_to_anchor=(-0.15, -0.12), fontsize=9)
    save(fig, "fig2_jmid_heading.png")


# --------------------------------------------------------------------------
def fig_jmid_mpc_view():
    def load(p):
        return [json.loads(l) for l in open(p)]
    old = load(os.path.join(B, "dbg_circle.jsonl"))
    new = load(os.path.join(B, "dbg_canon.jsonl"))
    k = 70   # t = 7.0 s in the head-on scenario (same scripted human in both runs)
    fig, axes = plt.subplots(1, 2, figsize=(12, 2.9), sharey=True)
    for ax, L, title, col in ((axes[0], old, "기존: JMID가 '거의 멈춘다'고 예측", C_OLD), (axes[1], new, "회전 정규화: 실제와 일치", C_NEW)):
        r = L[k]
        h = r["humans"][0]
        hx, hy = proj(h["x"], h["y"])
        true = [proj(h["x"] + h["vx"] * 0.25 * i, h["y"] + h["vy"] * 0.25 * i) for i in range(1, 5)]
        pred = [proj(*m[0]) for m in r["mid_mean"][1:5]]
        rob = [proj(x, y) for x, y in zip(*r["plan_xy"])]
        ax.plot(*zip(*rob), "-o", color="k", ms=4, label="로봇 MPC 계획 (1초)")
        ax.plot([hx] + [p[0] for p in true], [hy] + [p[1] for p in true], "-o", color=C_HUM, ms=4, label="사람 실제 이동 (1초)")
        ax.plot([hx] + [p[0] for p in pred], [hy] + [p[1] for p in pred], "-s", color=col, ms=5, label="JMID 예측 (1초)")
        ax.add_patch(Circle((rob[0][0], rob[0][1]), 0.25, color="k", alpha=0.25))
        ax.add_patch(Circle((hx, hy), 0.25, color=C_HUM, alpha=0.3))
        ax.set_title(title); ax.set_xlabel("경로 방향 거리 (m)"); ax.set_aspect("equal"); ax.grid(alpha=0.3)
        ax.set_xlim(1.5, 8.5); ax.set_ylim(-1.2, 1.2)
    axes[0].set_ylabel("좌우 (m)"); axes[0].legend(fontsize=8, loc="upper right")
    fig.suptitle("정면 보행자 장면 (t = 7 s): 사람은 0.7 m/s로 다가오는데 MPC는 '멈춘 사람'으로 계획 → 직진", fontsize=11, y=1.04)
    save(fig, "fig3_jmid_mpc_view.png")


# --------------------------------------------------------------------------
def fig_headon_timeline():
    old = json.load(open(os.path.join(B, "f1_fixed/traj/circle__headon__0.json")))
    new = json.load(open(os.path.join(B, "f2_fixed/traj/imp2_tuned__headon__0.json")))
    fig, axes = plt.subplots(1, 3, figsize=(14, 3.8))
    for r, col, lab in ((old, C_OLD, "기존"), (new, C_NEW, "개선")):
        t = np.array(r["t"]); R = np.array(r["robot"]); H = np.array(r["humans"])[:, 0, :]
        f_r = np.array([proj(x, y)[0] for x, y in R[:, :2]]); l_r = np.array([proj(x, y)[1] for x, y in R[:, :2]])
        axes[0].plot(f_r, l_r, color=col, lw=2.5, label=lab)
        axes[1].plot(t, r["dist"], color=col, lw=2, label=lab)
        axes[2].plot(t, R[:, 3], color=col, lw=2, label=lab)
    f_h = [proj(x, y)[0] for x, y in np.array(old["humans"])[:, 0, :2]]
    axes[0].plot(f_h, [0] * len(f_h), color=C_HUM, lw=1.5, ls="--", label="사람 경로 (정면)")
    axes[0].set_xlim(-1, 15); axes[0].set_ylim(-2, 1.5); axes[0].set_title("로봇 경로 (위에서 본 모습)")
    axes[0].set_xlabel("경로 방향 (m)"); axes[0].set_ylabel("좌우 (m)"); axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)
    axes[1].axhline(0.5, color="k", ls="--", lw=1); axes[1].text(1, 0.55, "접촉 (0.5 m)", fontsize=9)
    axes[1].set_xlim(0, 25); axes[1].set_title("사람과의 거리"); axes[1].set_xlabel("시간 (s)"); axes[1].set_ylabel("m"); axes[1].grid(alpha=0.3)
    axes[2].axhline(0, color="k", lw=0.8); axes[2].set_xlim(0, 25)
    axes[2].set_title("로봇 속도 (음수 = 후진)"); axes[2].set_xlabel("시간 (s)"); axes[2].set_ylabel("m/s"); axes[2].grid(alpha=0.3)
    axes[2].legend(fontsize=8)
    fig.suptitle("정면 보행자: 기존은 1.7 m 앞에서야 반응 → 후진(이후 목표까지 계속 후진) → 사람이 더 빨라 충돌 / 개선은 미리 오른쪽으로 비켜 통과", fontsize=11, y=1.05)
    save(fig, "fig4_headon_timeline.png")


# --------------------------------------------------------------------------
def fig_subgoal_concept():
    fig, axes = plt.subplots(1, 3, figsize=(14, 3.4))
    def base(ax, title):
        ax.set_xlim(-0.5, 10); ax.set_ylim(-2.4, 3.1); ax.set_aspect("equal"); ax.axis("off"); ax.set_title(title, fontsize=11)
        ax.plot([0, 9.5], [0, 0], color=C_GRAY, ls=":", lw=1)
        ax.add_patch(Circle((0.5, 0), 0.25, color="k")); ax.text(0.5, -0.6, "로봇", ha="center", fontsize=9)
        ax.plot(9.5, 0, "r*", ms=14); ax.text(9.5, -0.6, "목표", ha="center", fontsize=9)
    def human(ax, p, v, tca_pt):
        ax.add_patch(Circle(p, 0.25, color=C_HUM))
        ax.annotate("", xy=tca_pt, xytext=p, arrowprops=dict(arrowstyle="->", color=C_HUM, ls="--"))
        ax.add_patch(Circle(tca_pt, 0.25, color=C_HUM, alpha=0.3))
    def sub(ax, q, txt, dx=0.0, dy=-0.55, ha="center"):
        ax.plot(*q, "D", color=C_NEW, ms=9); ax.text(q[0] + dx, q[1] + dy, txt, ha=ha, va="top" if dy < 0 else "bottom", color=C_NEW, fontsize=9)
        ax.annotate("", xy=q, xytext=(0.8, 0), arrowprops=dict(arrowstyle="->", color=C_NEW, lw=2, connectionstyle="arc3,rad=-0.15"))
    base(axes[0], "① 마주 오는 사람: 서로 오른쪽")
    human(axes[0], (8.5, 0.1), None, (4.2, 0.1)); sub(axes[0], (2.9, -1.5), "서브골 (사람 옆 1.6 m)", dx=0.35, dy=0.05, ha="left")
    axes[0].text(6.5, 0.45, "6초 등속 연장", color=C_HUM, fontsize=9)
    base(axes[1], "② 앞의 느린 사람: 왼쪽으로 추월")
    human(axes[1], (2.5, 0), None, (4.0, 0)); sub(axes[1], (5.5, 1.6), "서브골", dx=0.35, dy=-0.05, ha="left")
    base(axes[2], "③ 가로지르는 사람: 그 사람 뒤쪽으로")
    human(axes[2], (5.0, 2.6), None, (5.0, -0.3)); sub(axes[2], (5.0, 1.3), "서브골 (지나간 자리)", dx=0.35, dy=0.05, ha="left")
    fig.text(0.5, -0.02, "판단 기준: 사람을 6초 앞까지 등속 연장 → 로봇 직선 경로와 1.2 m 이내로 가까워지면 서브골 생성. "
             "한 번 정한 쪽은 그 만남이 끝날 때까지 유지 (좌우 갈팡질팡 방지)", ha="center", fontsize=9.5)
    save(fig, "fig5_subgoal_concept.png")


# --------------------------------------------------------------------------
def fig_shield_case():
    old = json.load(open(os.path.join(B, "b10_rand20/traj/canon_sg__rand__2.json")))
    new = json.load(open(os.path.join(B, "b10_rand20/traj/canon_sg_sh__rand__2.json")))
    fig, axes = plt.subplots(1, 2, figsize=(13, 3.8))
    for r, col, lab in ((old, C_OLD, "실드 없음"), (new, C_NEW, "실드 있음")):
        t = np.array(r["t"]); axes[0].plot(t, r["dist"], color=col, lw=2, label=lab)
        R = np.array(r["robot"])
        axes[1].plot(*zip(*[proj(x, y) for x, y in R[:, :2]]), color=col, lw=2.5, label=lab)
    t = np.array(new["t"]); sh = np.array(new.get("shield", []) + [0] * (len(t) - len(new.get("shield", []))))[:len(t)]
    for i in range(len(t)):
        if sh[i]:
            axes[0].axvspan(t[i] - 0.05, t[i] + 0.05, color=C_NEW, alpha=0.15, lw=0)
    axes[0].axhline(0.5, color="k", ls="--", lw=1); axes[0].text(0.5, 0.55, "접촉 (0.5 m)", fontsize=9)
    axes[0].set_title("가장 가까운 사람과의 거리 (파란 음영 = 실드 개입)"); axes[0].set_xlabel("시간 (s)"); axes[0].set_ylabel("m")
    axes[0].legend(fontsize=9, loc="upper right"); axes[0].grid(alpha=0.3); axes[0].set_ylim(0, 4)
    H = np.array(old["humans"])
    for j in range(H.shape[1]):
        axes[1].plot(*zip(*[proj(x, y) for x, y in H[:, j, :2]]), color=C_HUM, lw=1, alpha=0.6)
    axes[1].set_title("로봇 경로 (초록 = 사람들)"); axes[1].set_xlabel("경로 방향 (m)"); axes[1].set_ylabel("좌우 (m)")
    axes[1].set_xlim(-0.5, 14.5); axes[1].set_ylim(-2, 2); axes[1].grid(alpha=0.3); axes[1].legend(fontsize=9, loc="upper right")
    fig.suptitle("무작위 시나리오 (서 있는 사람 + 느린 보행자 + 정면 보행자가 겹침): solver 연속 실패 구간에서 실드가 대신 회피", fontsize=11, y=1.03)
    save(fig, "fig6_shield_case.png")


# --------------------------------------------------------------------------
def fig_arrive():
    r = json.load(open(os.path.join(B, "b10_rand20/traj/canon_ecbf_sg_sh__rand__0.json")))
    R = np.array(r["robot"])
    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    P = np.array([proj(x, y) for x, y in R[:, :2]])
    ax.plot(P[:, 0], P[:, 1], color=C_OLD, lw=2.5, label="로봇 (도착 보조 없음)")
    gf, gl = proj(*S.GOAL)
    ax.plot(gf, gl, "r*", ms=16, label="목표"); ax.add_patch(Circle((gf, gl), 0.3, color="r", fill=False, ls="--"))
    ax.plot(P[-1, 0], P[-1, 1], "ks", ms=8); ax.annotate("목표 0.41 m 앞에서 정지\n(방향은 옆을 향함)", xy=(P[-1, 0], P[-1, 1]),
                                                       xytext=(P[-1, 0] - 2.6, P[-1, 1] + 0.9), arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax.set_xlim(10, 15); ax.set_ylim(-1.5, 1.5); ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_xlabel("경로 방향 (m)"); ax.set_ylabel("좌우 (m)"); ax.legend(fontsize=9, loc="lower right")
    ax.set_title("사람을 피해 옆으로 접근 → 1초 MPC가 '돌아서 들어가기'보다 '정지'를 선택", fontsize=10)
    save(fig, "fig7_arrive.png")


# --------------------------------------------------------------------------
def fig_ellipse():
    R = 0.76; k = 1.0
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.6))
    for ax, v in zip(axes, (0.0, 0.5, 1.2)):
        s = 0.5 * k * v; a = R + s
        lat = R / math.sqrt(1 - (s / a) ** 2) if v > 0 else R
        ax.add_patch(Circle((0, 0), R, fill=False, ec=C_OLD, lw=2, ls="--", label="원 (기존)"))
        ax.add_patch(Ellipse((s, 0), 2 * a, 2 * lat, fill=False, ec=C_NEW, lw=2.5, label="타원 (개선)"))
        ax.add_patch(Circle((0, 0), 0.25, color=C_HUM))
        if v > 0:
            ax.annotate("", xy=(0.9, 0), xytext=(0.15, 0), arrowprops=dict(arrowstyle="->", color=C_HUM, lw=2))
        ax.set_title(f"사람 속도 {v} m/s → 앞쪽 {R + k * v:.2f} m", fontsize=10)
        ax.set_xlim(-1.2, 2.4); ax.set_ylim(-1.3, 1.3); ax.set_aspect("equal"); ax.grid(alpha=0.3)
    axes[0].legend(fontsize=8, loc="lower left")
    fig.suptitle("사람 영역: 옆·뒤는 원과 같고, 걷는 방향 앞쪽만 1.0초 × 속도만큼 길어짐 (서 있으면 원과 동일)", fontsize=11)
    save(fig, "fig8_ellipse.png")


if __name__ == "__main__":
    fig_pipeline()
    fig_jmid_heading()
    fig_jmid_mpc_view()
    fig_headon_timeline()
    fig_subgoal_concept()
    fig_shield_case()
    fig_arrive()
    fig_ellipse()
