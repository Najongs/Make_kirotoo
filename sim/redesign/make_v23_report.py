"""results_v23.json + ../model/shape_contact_v23.json · shape_contact_v22base.json → 문서용 표(마크다운, 표준 출력)
+ 그림 v23_compare.png (figkit). 모든 수치는 [계산] (형상 훑기 · 계획 걸음 역동역학).
python make_v23_report.py
"""
import os, sys, json
sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
import figkit as fk
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MOD = os.path.join(HERE, "..", "model")
R = json.load(open(os.path.join(HERE, "results_v23.json")))
H = json.load(open(os.path.join(HERE, "results_hipwidth.json")))
SC = {k: {(t["half"], t["sweep"]): t for t in json.load(open(os.path.join(MOD, f)))["sweeps"]}
      for k, f in (("v22", "shape_contact_v22base.json"), ("v23", "shape_contact_v23.json"))}

# 형상에서 처음 닿는 각 (훑기 이름, 보이는 이름, 지금 소프트웨어 한계 v22 → v23)
ROWS = [("R_hip_yaw -", "고관절 요 안쪽 뒤 (한 다리)", "−20 → −14.9"),
        ("both hip_yaw inward-back", "고관절 요 안쪽 뒤 (두 다리 같이)", "짝 한계 합 −14.3"),
        ("R_hip_yaw +", "고관절 요 바깥", "20 → 20"),
        ("R_hip_roll + (inward, L at 0)", "고관절 롤 안쪽 (한 다리)", "2 → 2"),
        ("both hip_roll inward", "고관절 롤 안쪽 (두 다리 같이)", "짝 한계 합 2.74"),
        ("R_hip_roll - (out, arms 0)", "고관절 롤 바깥 (팔 0)", "−25 → −25"),
        ("R_hip_pitch -", "고관절 피치 −", "−117.6 → −117.6"),
        ("R_hip_pitch +", "고관절 피치 +", "114.5 → 114.5"),
        ("R_knee + (hip pitch 0)", "무릎", "117.6 → 117.6"),
        ("R_ankle_pitch -", "발목 피치 −", "−76.4 → −81.7"),
        ("R_ankle_pitch +", "발목 피치 +", "30 → 30"),
        ("R_ankle_roll -", "발목 롤 −", "−20 → −20"),
        ("R_ankle_roll +", "발목 롤 +", "20 → 20"),
        ("R_hip_roll + at R_hip_yaw -15", "롤 안쪽, 요 −15 에서", "짝 한계(롤 − 0.26·요)"),
        ("R_hip_roll + at R_hip_yaw 15", "롤 안쪽, 요 +15 에서", "")]


def contact(tag, half, task):
    return SC[tag][(half, task)]["first_hit"]


def main():
    print("| 관절 · 방향 | 반폭 40 처음 닿음 (°) | 반폭 36 처음 닿음 (°) | 차 | 소프트웨어 한계 (°) |")
    print("|---|---|---|---|---|")
    for task, name, lim in ROWS:
        a, b = contact("v22", 40.0, task), contact("v23", 36.0, task)
        print(f"| {name} | {a:.2f} | {b:.2f} | {b - a:+.2f} | {lim} |")
    print()
    G = {(g["base"], g["case"]): g for g in R["gait"]}
    K = {(g["half_mm"], g["case"]): g for g in H["gait"] if g["base"] == "v22_rl"}
    ST = {s["base"]: s["tau"] for s in R["static"]}
    SK = {s["half_mm"]: s["tau"] for s in H["static"] if s["base"] == "v22_rl"}
    JT = ("hip_roll", "ankle_roll", "hip_pitch", "knee", "ankle_pitch", "hip_yaw")
    print("| 관절 | 걸음 | v22_rl 반폭 40 (N·m) | v23_rl (N·m) | 차 | 앞선 추정(압력 중심 옛 발 원점) |")
    print("|---|---|---|---|---|---|")
    for jt in JT:
        for c, cn in (("v0.2_ctrl", "0.2 m/s 계획"), ("v0.2_rl", "0.2 m/s 학습 걸음 박자")):
            a = G[("v22_rl", c)]["joints"][jt]["rms"]; b = G[("v23_rl", c)]["joints"][jt]["rms"]
            k = K[(36.0, c)]["joints"][jt]["rms"]
            print(f"| {jt} | {cn} | {a:.3f} | {b:.3f} | {100 * (b / a - 1):+.1f} % | {100 * (k / a - 1):+.1f} % |")
        a, b, k = ST["v22_rl"][jt], ST["v23_rl"][jt], SK[36.0][jt]
        print(f"| {jt} | 한 발 지지 정적 | {a:.3f} | {b:.3f} | {100 * (b / a - 1):+.1f} % | {100 * (k / a - 1):+.1f} % |")
    for c in ("v0.2_ctrl", "v0.2_rl"):
        a, b = G[("v22_rl", c)], G[("v23_rl", c)]
        print(f"| 다리 토크 제곱합 | {c} | {a['sum_tau2_mean']:.2f} | {b['sum_tau2_mean']:.2f} | "
              f"{100 * (b['sum_tau2_mean'] / a['sum_tau2_mean'] - 1):+.1f} % | |")
        print(f"| 걷는 중 다리 사이 가장 좁은 틈 (mm) | {c} | {a['leg_gap_mm']:.1f} | {b['leg_gap_mm']:.1f} | | |")
    print(f"\n발자국 폭(두 발 원점): {R['foot_width_mm']}, 질량 g: {R['mass_g']}")

    # ---- 그림
    fig, axs = fk.subplots(1, 2, width_px=1600, height_px=900)
    fig.suptitle("반폭 36: 한계 안쪽까지 줄어든 범위는 요 안쪽(24.9 → 16.5°)뿐\n발목 피치는 76 → 83° 로 늘고, 고관절 롤 짐은 −7 ~ −10 % [계산]",
                 x=0.02, ha="left", fontsize=14)
    sel = [("R_hip_yaw -", "요 안쪽"), ("R_hip_yaw +", "요 바깥"), ("R_hip_roll + (inward, L at 0)", "롤 안쪽"),
           ("R_hip_roll - (out, arms 0)", "롤 바깥"), ("R_hip_pitch -", "피치 −"), ("R_hip_pitch +", "피치 +"),
           ("R_knee + (hip pitch 0)", "무릎"), ("R_ankle_pitch -", "발목 피치 −"), ("R_ankle_pitch +", "발목 피치 +"),
           ("R_ankle_roll -", "발목 롤 −"), ("R_ankle_roll +", "발목 롤 +")]
    y = np.arange(len(sel))
    a = np.array([contact("v22", 40.0, t) for t, _ in sel]); b = np.array([contact("v23", 36.0, t) for t, _ in sel])
    ax = axs[0]
    ax.barh(y + 0.2, a, 0.4, color="#9aa5b1", label="반폭 40 (v22)")
    ax.barh(y - 0.2, b, 0.4, color="#2f6db5", label="반폭 36 (v23)")
    for yi, ai, bi in zip(y, a, b):
        if abs(bi - ai) > 0.3:
            ax.text(max(ai, bi) + 2, yi, f"{ai:.1f} → {bi:.1f}", va="center", fontsize=10, color=fk.INK)
    ax.set_yticks(y); ax.set_yticklabels([n for _, n in sel]); ax.invert_yaxis()
    ax.set_xlabel("형상에서 처음 닿는 각 (°, 한 다리, 다른 다리 0)")
    ax.set_xlim(0, 150); ax.legend(loc="lower right", fontsize=10)
    ax.set_title("관절 범위: 형상 훑기", fontsize=12, loc="left")
    ax = axs[1]
    items = [("hip_roll", "v0.2_ctrl", "고관절 롤\n계획 걸음"), ("hip_roll", "v0.2_rl", "고관절 롤\n학습 박자"),
             ("hip_roll", "static", "고관절 롤\n한 발 정적"), ("ankle_roll", "v0.2_ctrl", "발목 롤\n계획 걸음"),
             ("ankle_roll", "v0.2_rl", "발목 롤\n학습 박자"), ("ankle_roll", "static", "발목 롤\n한 발 정적")]
    def val(base, jt, c):
        return ST[base][jt] if c == "static" else G[(base, c)]["joints"][jt]["rms"]
    x = np.arange(len(items))
    va = np.array([val("v22_rl", j, c) for j, c, _ in items]); vb = np.array([val("v23_rl", j, c) for j, c, _ in items])
    ax.bar(x - 0.2, va, 0.4, color="#9aa5b1", label="v22_rl 반폭 40")
    ax.bar(x + 0.2, vb, 0.4, color="#2f6db5", label="v23_rl 반폭 36")
    for xi, p, q in zip(x, va, vb):
        ax.text(xi + 0.2, q + 0.03, f"{100 * (q / p - 1):+.0f}%", ha="center", fontsize=10, color=fk.INK)
    ax.set_xticks(x); ax.set_xticklabels([n for _, _, n in items], fontsize=10)
    ax.set_ylabel("토크 (N·m, 걸음은 제곱평균, 정적은 평균)")
    ax.set_ylim(0, 1.45); ax.legend(loc="upper right", fontsize=10)
    ax.set_title("서보 짐: 계획 걸음 역동역학 (같은 발 자리, 0.2 m/s)", fontsize=12, loc="left")
    fig.text(0.02, 0.015, "발목 롤은 계획 압력 중심을 발목 축에 둔 값입니다. 옛 발 원점(4 mm 바깥)에 두면 +10 % (앞선 추정).",
             fontsize=10, color=fk.MUTED)
    fig.subplots_adjust(left=0.1, right=0.98, top=0.82, bottom=0.17, wspace=0.28)
    fk.save(fig, os.path.join(HERE, "v23_compare.png"))


if __name__ == "__main__":
    main()
