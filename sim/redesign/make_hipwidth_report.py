"""results_hipwidth.json + ../model/shape_contact_hipwidth.json → 문서용 표(마크다운, 표준 출력) + 그림 hipwidth.png (figkit)."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
sys.path.insert(0, "/home/kiro-ai/NAJY/claude-dotfiles/common/bin")
import figkit as fk

r = json.load(open(os.path.join(HERE, "results_hipwidth.json")))
sc = json.load(open(os.path.join(HERE, "..", "model", "shape_contact_hipwidth.json")))
G = {(g["base"], g["case"], round(g["half_mm"])): g for g in r["gait"]}
ST = {(s["base"], round(s["half_mm"])): s["tau"] for s in r["static"]}
SW = {(round(x["half"]), x["sweep"]): x["first_hit"] for x in sc["sweeps"]}
# 시작 자세에서 이미 겹친 쌍은 훑기에서 빠진다(baseline > 0): 그 값은 쓰지 않는다
OVL = {(round(x["half"]), x["sweep"]) for x in sc["sweeps"] if x["baseline"] > 0}
GZ = {round(x["half"]): x["gap_mm"] for x in sc["gap_zero"]}
HS = sorted({k[2] for k in G}, reverse=True)
MARGIN = 1.5
# 지금 소프트웨어 한계(kitoru_v22_rl.xml · joints.csv): 고관절 요 ±20, 고관절 롤 안쪽 +2, 발목 피치 −75
LIM = {"R_hip_yaw -": 20.0, "R_hip_roll + (inward, L at 0)": 2.0, "R_ankle_pitch -": 75.0}


def pct(a, b):
    return 100 * (a / b - 1)


def torque_table(base, case):
    b = G[(base, case, 40)]; sb = ST[(base, 40)]
    print(f"\n#### {base}, {case}\n")
    print("| 반폭 mm | 엉덩이 롤 RMS | 발목 롤 RMS | 무릎 RMS | 엉덩이 피치 RMS | Σ토크² | 정적 엉덩이 롤 | 정적 발목 롤 | 다리 최소 간격(충돌 상자) mm |")
    print("|---|---|---|---|---|---|---|---|---|")
    for h in HS:
        g = G.get((base, case, h))
        if not g:
            continue
        j, jb = g["joints"], b["joints"]; s = ST[(base, h)]
        cell = lambda k: f"{j[k]['rms']:.3f} ({pct(j[k]['rms'], jb[k]['rms']):+.1f} %)"
        print(f"| {h} | {cell('hip_roll')} | {cell('ankle_roll')} | {cell('knee')} | {cell('hip_pitch')} | "
              f"{g['sum_tau2_mean']:.2f} ({pct(g['sum_tau2_mean'], b['sum_tau2_mean']):+.1f} %) | "
              f"{s['hip_roll']:.3f} ({pct(s['hip_roll'], sb['hip_roll']):+.1f} %) | {s['ankle_roll']:.3f} ({pct(s['ankle_roll'], sb['ankle_roll']):+.1f} %) | {g['leg_gap_mm']:.1f} |")


ROWS = [("R_hip_yaw -", "고관절 요 안쪽 뒤(오른 −)"), ("R_hip_yaw +", "고관절 요 바깥(오른 +)"),
        ("R_hip_roll + (inward, L at 0)", "고관절 롤 안쪽(한 다리)"), ("both hip_roll inward", "고관절 롤 안쪽(두 다리 같이)"),
        ("R_hip_roll + at R_hip_yaw -15", "고관절 롤 안쪽(요 −15° 잡고)"), ("R_hip_roll - (out, arms 0)", "고관절 롤 바깥(팔 0)"),
        ("R_hip_pitch -", "고관절 피치 앞"), ("R_hip_pitch +", "고관절 피치 뒤"),
        ("R_ankle_pitch -", "발목 피치 −"), ("R_ankle_pitch +", "발목 피치 +"),
        ("R_ankle_roll -", "발목 롤 −"), ("R_ankle_roll +", "발목 롤 +")]


def range_table():
    hs = sorted({k[0] for k in SW}, reverse=True)
    print("\n| 형상 처음 닿는 각(°) | " + " | ".join(f"반폭 {h}" for h in hs) + " |")
    print("|---" * (len(hs) + 1) + "|")
    for key, ko in ROWS:
        cells = ["— (시작 자세가 이미 닿음)" if (h, key) in OVL else "—" if SW.get((h, key)) is None else f"{SW[(h, key)]:.2f}" for h in hs]
        print(f"| {ko} | " + " | ".join(cells) + " |")
    print("| 영점 자세 두 다리 사이(형상 격자, ±1 mm) | " + " | ".join(f"{GZ[h]:.1f}" if h in GZ else "—" for h in hs) + " |")


if __name__ == "__main__":
    for base in ("v22_rl", "v21_rl"):
        torque_table(base, "v0.2_ctrl")
    torque_table("v22_rl", "v0.2_rl")
    range_table()
    # 그림: 왼쪽 걷기 토크 변화, 오른쪽 형상 범위(여유 1.5° 뺀 값)와 지금 소프트웨어 한계
    fig, axs = fk.subplots(1, 2, width_px=1600, height_px=900)
    fig.suptitle("고관절 반폭을 줄이면 엉덩이 롤은 줄지만 고관절 요 · 발목 피치 범위가 먼저 줄어듭니다", x=0.02, ha="left", fontsize=16)
    hs = [h for h in HS if h >= 33]
    b = G[("v22_rl", "v0.2_ctrl", 40)]["joints"]
    for k, ko, ls in (("hip_roll", "엉덩이 롤", "-"), ("ankle_roll", "발목 롤", "--"), ("knee", "무릎", ":")):
        axs[0].plot(hs, [pct(G[("v22_rl", "v0.2_ctrl", h)]["joints"][k]["rms"], b[k]["rms"]) for h in hs], ls, marker="o", lw=2.2, label=ko)
    sb = G[("v22_rl", "v0.2_ctrl", 40)]["sum_tau2_mean"]
    axs[0].plot(hs, [pct(G[("v22_rl", "v0.2_ctrl", h)]["sum_tau2_mean"], sb) for h in hs], "-.", marker="s", lw=2.2, label="다리 12관절 Σ토크²")
    axs[0].axhline(0, color=fk.INK, lw=1)
    axs[0].set_xlabel("고관절 반폭 mm (발 자리 그대로)"); axs[0].set_ylabel("반폭 40 대비 걷기 RMS 변화 %")
    axs[0].set_title("걷기 토크 [계산, v22_rl, 0.2 m/s 계획 걸음]", fontsize=12)
    axs[0].invert_xaxis(); axs[0].legend(fontsize=10, loc="lower left")
    hs2 = sorted({k[0] for k in SW}, reverse=True)
    for key, ko, ls in (("R_hip_yaw -", "고관절 요 (한계 20°)", "-"), ("R_ankle_pitch -", "발목 피치 − (한계 75°)", "--"),
                        ("R_hip_roll + (inward, L at 0)", "고관절 롤 안쪽 (한계 2°)", ":")):
        v = [SW[(h, key)] - MARGIN - LIM[key] for h in hs2]
        axs[1].plot(hs2, v, ls, marker="o", lw=2.2, label=ko)
    axs[1].axhline(0, color=fk.INK, lw=1.2)
    axs[1].text(39.8, 0.4, "0 아래 = 지금 범위가 줄어듦", color=fk.INK, fontsize=10, ha="left")
    axs[1].set_xlabel("고관절 반폭 mm (발 자리 그대로)"); axs[1].set_ylabel("(형상 처음 닿는 각 − 1.5°) − 지금 한계, °")
    axs[1].set_title("가동 범위 여유 [계산, 형상 솔리드 훑기]", fontsize=12)
    axs[1].invert_xaxis(); axs[1].legend(fontsize=10, loc="lower left")
    fk.save(fig, os.path.join(HERE, "hipwidth.png"))
