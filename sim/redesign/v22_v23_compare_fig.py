#!/usr/bin/env python3
"""v22 몸 대 v23 몸 — 강화학습 다시 학습 결과로 본 설계 이득 (그림 한 장).

숫자는 모두 kitoru-rl `docs/branches/fullseq.md` 12-06 ~ 12-07 절에서 옮김 [시뮬 실측, MuJoCo 세계 1024개, 측정 시드 0]:
- 걷기: 「결과 — v23 걷기 이어 학습 br_v23_walk_cont_s{0,1}」(v22 배포본 walk_cw_s1 에서 xml 만 v23 으로 1200반복)
- 일어나기 같은 처방: 「같은 처방 몸 비교: 처음부터 시험 117 → 121 처방 model_1998」
- 지금 후보: 「결과 — scrH」 표, v22 배포본 그대로 v23 몸: getup.md 진단(현황판 단기 ① 2ec6cf6)
설계 기대(계산): sim/redesign/REDESIGN_TORQUE_STUDY.md · out20/PRINT_v3/README.md (계획 걸음 역동역학)
실행: sim/.venv/bin/python sim/redesign/v22_v23_compare_fig.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
import figkit as fk  # noqa: E402
import numpy as np  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "v22_v23_compare.png")

# 걷기 관절별 RMS 비 (v23 ÷ v22, 좌우 평균), 학습 시드 0 · 1, 설계 기대(계산, 없으면 None)
JOINTS = [
    ("엉덩이 롤", 0.984, 0.975, 0.93),
    ("발목 롤", 0.925, 0.955, 0.915),
    ("엉덩이 피치", 1.053, 1.050, 1.00),
    ("무릎", 1.012, 1.051, None),
    ("발목 피치", 0.966, 0.987, None),
    ("고관절 요", 0.820, 0.869, None),
]
# 일어나기 같은 처방(처음부터 시험 117 → 121), 서보 0.7배 + 전류 제한 누움 · 엎드림 평균 %
GETUP_V22 = [95.1, 97.0, 93.4, 95.6]
GETUP_V23 = [77.8, 88.9, 87.0, 90.6, 46.9, 0.0]
# 일어나기 서보 0.7배 평균 %: v22 배포본(v22 몸) · 같은 정책을 v23 몸에 · v23 새 후보 scrH 시드 0 · 1
CAND = [("v22 몸\nv22\n정책", 94.9), ("v23 몸\nv22\n정책", (83.8 + 74.0) / 2),
        ("v23 몸\n새 정책\n시드 0", 97.1), ("v23 몸\n새 정책\n시드 1", 98.0)]

C_S0, C_S1, C_EXP = "#2f6db5", "#d9822b", "#1c1c1c"
C_V22, C_V23 = "#7a8691", "#2f6db5"

fig, axes = fk.subplots(1, 3, width_px=1600, height_px=1000)
fig.subplots_adjust(left=0.10, right=0.985, top=0.80, bottom=0.20, wspace=0.55)
fig.suptitle("v23 몸(고관절 반폭 40 → 36 mm)은 걷기 엉덩이 롤 부담을 계산(−7 %)보다 적게(−2 %) 줄였고,\n"
             "일어나기는 v22 정책 그대로면 떨어지지만 v23 몸에서 새로 배우면 v22 배포본보다 높다",
             x=0.02, ha="left", fontsize=15)
fig.text(0.02, 0.865, "시뮬 실측 · MuJoCo 세계 1024개 · 학습 시드 0 · 1 · 출처 kitoru-rl docs/branches/fullseq.md (12-06 ~ 12-07)",
         color=fk.MUTED, fontsize=11)

# (가) 걷기 관절별 부담
ax = axes[0]
y = np.arange(len(JOINTS))[::-1]
for yi, (name, s0, s1, exp) in zip(y, JOINTS):
    ax.plot([(s0 - 1) * 100, (s1 - 1) * 100], [yi, yi], color=fk.GRID, lw=3, zorder=1)
    ax.scatter((s0 - 1) * 100, yi, s=70, color=C_S0, zorder=3, label="학습 시드 0" if yi == y[0] else None)
    ax.scatter((s1 - 1) * 100, yi, s=70, color=C_S1, marker="s", zorder=3, label="학습 시드 1" if yi == y[0] else None)
    if exp is not None:
        ax.scatter((exp - 1) * 100, yi, s=90, facecolor="none", edgecolor=C_EXP, marker="D", lw=1.6, zorder=4,
                   label="설계 계산 기대" if yi == y[0] else None)
ax.axvline(0, color=fk.MUTED, lw=1)
ax.set_yticks(y)
ax.set_yticklabels([j[0] for j in JOINTS])
ax.set_xlim(-21, 8)
ax.set_xlabel("걷기 관절 토크 RMS 변화 %\n(v23 ÷ v22 − 1, 앞 0.3 m/s)\n속도 +3.1 · 0.0 %, 1 m 당 에너지 −7.3 · −1.8 %")
ax.set_title("(가) 걷기: 같은 이어 학습", loc="left", fontweight="bold")
ax.legend(loc="upper left", fontsize=10, frameon=False, ncol=2, columnspacing=0.8, handletextpad=0.3)
ax.set_ylim(-0.6, len(JOINTS) + 1.4)

# (나) 일어나기 같은 처방
ax = axes[1]
rng = np.random.default_rng(0)
for xi, vals, col in ((0, GETUP_V22, C_V22), (1, GETUP_V23, C_V23)):
    xs = xi + rng.uniform(-0.12, 0.12, len(vals))
    ax.scatter(xs, vals, s=80, color=col, zorder=3)
    ax.hlines(np.median(vals), xi - 0.25, xi + 0.25, color=fk.INK, lw=2, zorder=2)
ax.set_xticks([0, 1])
ax.set_xticklabels(["v22 몸\n(4판)", "v23 몸\n(6판)"])
ax.set_xlim(-0.6, 1.6)
ax.set_ylim(-5, 105)
ax.set_ylabel("서보 0.7배에서 일어난 비율 %")
ax.set_title("(나) 일어나기: 같은 처방 처음부터", loc="left", fontweight="bold")
ax.text(1.13, 7, "2판 실패", fontsize=10, color=fk.INK)
ax.text(-0.55, 52, "누움 · 엎드림 평균\n가로줄 = 가운데값\n일어나는 시간\nv22 1.8 ~ 2.2 s\nv23 2.4 ~ 3.2 s", fontsize=10, color=fk.INK)

# (다) 지금 정책
ax = axes[2]
xs = np.arange(len(CAND))
cols = [C_V22, "#b5452f", C_V23, C_V23]
bars = ax.bar(xs, [c[1] for c in CAND], color=cols, width=0.65)
for b, (_, v) in zip(bars, CAND):
    ax.text(b.get_x() + b.get_width() / 2, v + 1.0, f"{v:.1f}", ha="center", fontsize=11, fontweight="bold")
ax.set_xticks(xs)
ax.set_xticklabels([c[0] for c in CAND], fontsize=10)
ax.set_ylim(60, 104)
ax.set_ylabel("서보 0.7배에서 일어난 비율 %")
ax.set_title("(다) 일어나기: 배포 정책", loc="left", fontweight="bold")

fk.save(fig, OUT)
print(OUT)
