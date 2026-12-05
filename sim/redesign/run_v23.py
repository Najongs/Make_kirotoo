"""새 형상 v23(고관절 반폭 36, 발 자리 그대로, 소유자 2026-12-06) 을 v22_rl(반폭 40) 과 같은 계획 걸음 역동역학으로 견준다.
run_hipwidth.py 와 같은 방법(걸음 두 가지 · 정적 한 발 지지)이고, 모델은 손대지 않고 그대로 쓴다. 발자국 폭은 모델마다
영점 자세의 두 발 원점 거리(v22 80 mm, v23 72 mm — 발판 자리는 같음).
python run_v23.py → results_v23.json (CPU 1–2 분)
"""
import sys, os, json, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import mujoco
import rd_common as R
import run_study as S
import run_hipwidth as H
from multiprocessing import Pool

H.BASES["v23_rl"] = (os.path.join(R.SIM, "model", "kitoru_v23_rl.xml"), "closed_loop_fit_kitoru_v23.json")
MODELS = ("v22_rl", "v23_rl")


def build_asis(h):
    return mujoco.MjSpec.from_file(R.XML21).compile()


H.build_keep = build_asis          # gait_one / static_one 가 부르는 모델 만들기를 「그대로」로 바꿈
_plan = R.plan_gait


def foot_width(m):
    """영점 자세에서 두 발 몸체 원점 사이 y 거리. v22 는 80 mm, v23 은 발목(발 원점)이 4 mm 씩 안으로 들어와 72 mm —
    발판은 그대로 두었으므로 이 폭으로 걸어야 「발 자리 그대로」(80 을 쓰면 발판이 8 mm 넓게 벌어짐)"""
    d = mujoco.MjData(m); mujoco.mj_kinematics(m, d)
    return float(abs(d.body("L_foot").xpos[1] - d.body("R_foot").xpos[1]))


def plan_own_width(m, width, *a, **k):
    return _plan(m, foot_width(m), *a, **k)


R.plan_gait = plan_own_width       # gait_one / static_one 은 폭 0.080 을 넘기는데, 모델마다 제 발 자리 폭으로 바꿈


def main():
    out = dict(note="v23 (hip half 36, feet kept) vs v22_rl, models as exported", crouch=S.CROUCH, lift=S.LIFT)
    out["git_sha"] = subprocess.run(["git", "-C", R.HERE, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    gj = [(b, 0.0, c) for b in MODELS for c in ("v0.2_ctrl", "v0.2_rl")]
    sj = [(b, 0.0) for b in MODELS]
    with Pool(len(gj) + len(sj)) as p:
        g = p.map_async(H.gait_one, gj); st = p.map_async(H.static_one, sj)
        out["gait"] = g.get(); out["static"] = [dict(base=a, tau=c) for a, _, c in st.get()]
    for b in MODELS:
        H.set_base(b); m = build_asis(0)
        out.setdefault("mass_g", {})[b] = float(m.body_subtreemass[1] * 1000)
        out.setdefault("foot_width_mm", {})[b] = foot_width(m) * 1000
    json.dump(out, open(os.path.join(R.HERE, "results_v23.json"), "w"), indent=1, ensure_ascii=False)
    for r in out["gait"]:
        j = r["joints"]
        print(f"{r['base']} {r['case']:10s} " + " ".join(f"{k[:6]}={j[k]['rms']:.3f}" for k in S.JT)
              + f" S={r['sum_tau2_mean']:.2f} gap={r['leg_gap_mm']:.1f} {r['leg_gap_pair']} mass={r['mass_g']:.0f}")
    print("foot width mm", out["foot_width_mm"])
    for s in out["static"]:
        print("static", s["base"], {a: round(b, 3) for a, b in s["tau"].items()})


if __name__ == "__main__":
    main()
