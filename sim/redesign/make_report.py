"""results.json → 문서용 표(마크다운, 표준 출력) + 그림 redesign_torque.png (figkit)."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
sys.path.insert(0, "/home/kiro-ai/NAJY/claude-dotfiles/common/bin")
import numpy as np

r = json.load(open(os.path.join(HERE, "results.json")))
JT = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
JS = ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
KO = {"hip_yaw": "엉덩이 요", "hip_roll": "엉덩이 롤", "hip_pitch": "엉덩이 피치", "knee": "무릎", "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤"}
NAME = {"base": "기준 v21_rl", "A_hip30": "A 고관절 반폭 30 mm", "B_upper-300g": "B 윗몸 −300 g", "B2_head-130g": "B2 머리 −130 g",
        "C_batt_low": "C 몸통 배터리 낮은 가운데로", "Cp_pack_back": "참고 6000 mAh 팩 등 배낭", "Cp_pack_low": "참고 6000 mAh 팩 낮은 가운데",
        "D_leg-20mm": "D 허벅지 · 정강이 각 −20 mm", "E_legend-20%": "E 다리 끝 질량 −20 %", "F_A+B+C": "F = A+B+C",
        "G_A+B+C+E": "G = A+B+C+E", "arm_x0.5": "참고 회전자 관성 ×0.5", "arm_x2": "참고 회전자 관성 ×2", "arm_x0": "참고 회전자 관성 0"}
G = {(g["case"], g["variant"]): g for g in r["gait"]}
S = r["static"]


def pct(a, b):
    return f"{100 * (a / b - 1):+.0f} %"


def table(case):
    b = G[(case, "base")]
    print(f"\n#### {case}\n")
    print("| 변형 | " + " | ".join(f"{KO[j]} RMS (기준 대비)" for j in JT) + " | 가장 센 관절 2초 창 최대 | Σ토크² 평균 (기준 대비) | 정적 엉덩이 롤 · 엉덩이 피치 · 무릎 · 발목 피치 · 발목 롤 | 걸음 길이 · 발 못 닿음 | 압력중심 밖 % | 다리 사이 최소 간격 |")
    print("|---" * (len(JT) + 7) + "|")
    for v in NAME:
        g = G.get((case, v))
        if not g:
            continue
        cells = [f"{g['joints'][j]['rms']:.2f} ({pct(g['joints'][j]['rms'], b['joints'][j]['rms'])})" if v != "base" else f"{g['joints'][j]['rms']:.2f}" for j in JT]
        top = g["top_joint"]; s = S[v]["tau"]
        reach = f"{g['step_len_m']*1000:.0f} mm · {g['foot_err_max_mm']:.0f} mm"
        print(f"| {NAME[v]} | " + " | ".join(cells) + f" | {KO[top]} {g['joints'][top]['max2s']:.2f} | {g['sum_tau2_mean']:.1f} ({pct(g['sum_tau2_mean'], b['sum_tau2_mean'])})"
              + f" | {' · '.join(f'{s[j]:.2f}' for j in JS)} | {reach} | {100*g['cop_outside_frac']:.0f} | {g['leg_gap_mm']:.0f} mm |")


for c in r["cases"]:
    table(c)

print("\n#### 엉덩이 피치 나누기 (RMS, N·m; 따로 잰 RMS 라 더해서 합이 되지 않음)\n")
print("| 걸음 | 변형 | 전체 | 평균 | 중력 몫 | 링크 관성 몫 | 회전자 관성 몫 |\n|---|---|---|---|---|---|---|")
for c in ("v0.2_ctrl", "v0.2_rl"):
    for v in ("base", "G_A+B+C+E", "arm_x0.5", "arm_x2", "arm_x0"):
        h = G[(c, v)]["joints"]["hip_pitch"]
        print(f"| {c} | {NAME[v]} | {h['rms']:.2f} | {h['mean']:+.2f} | {h['grav_rms']:.2f} | {h['link_rms']:.2f} | {h['arm_rms']:.2f} |")

print("\n#### 걸음 길이 한계 (0.5 s/걸음, 웅크림 25 mm, 발 목표에 못 닿은 최대 거리 mm)\n")
for x in r["reach"]:
    print(f"- {NAME[x['variant']]} 보폭 {x['stride']*1000:.0f} mm → {x['foot_err_max_mm']:.1f} mm")

print("\n#### 질량 표 (기준 v21_rl, 영점 자세, 무게중심 높이는 바닥 기준)\n")
print("| 몸체 | g | 무게중심 높이 mm | 무게중심 앞뒤 mm |\n|---|---|---|---|")
for x in r["mass_table"]["rows"]:
    print(f"| {x['body']} | {x['g']:.1f} | {x['com_z_mm']:.0f} | {x['com_x_mm']:.0f} |")
print(f"| 합 | {r['mass_table']['total_g']:.1f} | {r['mass_table']['com_z_mm']:.0f} | |")

# ---------------------------------------------------------------- 그림
import figkit as fk
case = "v0.2_ctrl"
order = ["A_hip30", "B_upper-300g", "B2_head-130g", "C_batt_low", "D_leg-20mm", "E_legend-20%", "F_A+B+C", "G_A+B+C+E", "arm_x0.5"]
b = G[(case, "base")]
fig, axs = fk.subplots(1, 2, width_px=1600, height_px=900)
y = np.arange(len(order))
cols = {"hip_roll": "#2a6fb0", "hip_pitch": "#d1661f", "knee": "#3a8f4a"}
h = 0.26
for k, (j, c) in enumerate(cols.items()):
    vals = [100 * (G[(case, v)]["joints"][j]["rms"] / b["joints"][j]["rms"] - 1) if v != "D_leg-20mm" else
            100 * (G[("v0.2_rl", v)]["joints"][j]["rms"] / G[("v0.2_rl", "base")]["joints"][j]["rms"] - 1) for v in order]
    axs[0].barh(y + (k - 1) * h, vals, h, color=c, label=KO[j])
axs[0].set_yticks(y); axs[0].set_yticklabels([NAME[v] for v in order]); axs[0].set_ylim(len(order) - 0.5, -1.1)
axs[0].axvline(0, color=fk.INK, lw=1); axs[0].axvline(-44, color=fk.MUTED, lw=1.2, ls="--")
axs[0].text(-43, -0.75, "필요한 −44 %", color=fk.INK, ha="left", va="center", fontsize=10)
axs[0].text(35, order.index("D_leg-20mm"), "0.4 초/걸음 값*", color=fk.INK, ha="left", va="center", fontsize=10)
ia = order.index("arm_x0.5"); axs[0].plot([-12], [ia], marker="D", ms=9, color=fk.INK, ls="none")
axs[0].text(-10, ia - 0.47, "◆ 강화학습 실측 −12 %", color=fk.INK, ha="left", va="center", fontsize=10)
axs[0].set_xlabel("걷기 관절 토크 RMS 변화, 기준 대비 % (0.2 m/s 계획 걸음 역동역학)")
axs[0].legend(loc="upper right", fontsize=10)
axs[0].set_xlim(-50, 70)
vals = [100 * (S[v]["tau"]["hip_roll"] / S["base"]["tau"]["hip_roll"] - 1) for v in order]
axs[1].barh(y, vals, 0.5, color="#2a6fb0")
axs[1].set_yticks(y); axs[1].set_yticklabels([]); axs[1].set_ylim(len(order) - 0.5, -1.1); axs[1].axvline(0, color=fk.INK, lw=1)
axs[1].set_xlabel("한 발 지지 정적 엉덩이 롤 토크 변화, 기준 대비 %")
axs[1].set_xlim(-50, 20)
for i, vv in enumerate(vals):
    axs[1].text(vv - 1 if vv < 0 else vv + 1, i, f"{vv:+.0f} %", va="center", ha="right" if vv < 0 else "left", fontsize=10, color=fk.INK)
fig.suptitle("설계를 다 묶어도 엉덩이 피치는 5 % 만 줄어 −44 % 에 못 닿는다(엉덩이 롤은 −25 %)", x=0.02, ha="left")
fig.text(0.02, 0.005, "키토루 v21_rl 3180 g, 0.2 m/s · 0.5 초/걸음 계획 걸음(ZMP 미리보기 + 전신 역기구학)을 역동역학으로 잼 [계산]; 정책 없음, 시드 없음(결정적).\n* D 는 0.5 초/걸음 · 보폭 100 mm 에 발이 22 mm 못 닿아 0.4 초/걸음 · 보폭 80 mm 값",
         fontsize=10, color=fk.MUTED)
fig.tight_layout(rect=(0, 0.06, 1, 0.94))
fk.save(fig, os.path.join(HERE, "redesign_torque.png"))
