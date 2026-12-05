"""고관절 반폭 고르기(소유자 2026-12-06 「가벼운 묶음」): 반폭 40 → 30 · 33 · 35 mm 를 「발 자리 그대로」 꼴로 다시 잰다.

발 자리 그대로: 고관절 요 링크를 안쪽으로 Δ = 40 − 반폭 만큼 옮기고, 발 몸체(발판 · 패드)만 바깥으로 Δ 옮긴다
(발목 롤 축은 다리를 따라 안쪽으로 감 — CAD 의 FOOT_OUT_MM 10 → 10 + Δ 와 같다). 그래서 두 발 중심 간격 ·
발자국 계획 폭(80 mm)은 그대로이고, 발목 롤 축 ↔ 발 중심 레버만 10 → 10 + Δ mm 로 는다.
run_study.py 의 A(반폭 30, 발도 같이 안쪽 · 발자국 폭 60 mm)와 다른 점이다.

기준 모델 둘: v21_rl(앞 연구와 같은 기준) · v22_rl(지금 형상, 충돌 상자가 형상 복셀에 맞춤 → 다리 간격은 이쪽을 씀).
다리 간격: 걷는 동안 오른 다리 ↔ 왼 다리(고관절 롤 링크 · 허벅지 · 정강이 · 발목 링크 · 발) 충돌 형상 사이 가장 짧은 거리.
python run_hipwidth.py → results_hipwidth.json (CPU 몇 분)
"""
import sys, os, json, math, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import mujoco
import rd_common as R
import run_study as S
from multiprocessing import Pool

BASES = {"v21_rl": (os.path.join(R.SIM, "model", "kitoru_v21_rl.xml"), "closed_loop_fit_kitoru_v21.json"),
         "v22_rl": (os.path.join(R.SIM, "model", "kitoru_v22_rl.xml"), "closed_loop_fit_kitoru_v22.json")}
HALVES = (0.040, 0.039, 0.038, 0.037, 0.036, 0.035, 0.034, 0.033, 0.030)
LEGS = ("_hip_roll_link", "_thigh", "_shank", "_ankle_link", "_foot")


def set_base(name):
    xml, loop = BASES[name]
    R.XML21 = xml; R.C.XML = xml
    R.C.LOOP = json.load(open(os.path.join(R.SIM, "model", loop)))
    R.C._B = np.radians(R.C.LOOP["beta_deg"]); R.C._A = np.radians(R.C.LOOP["crank_deg"])


def build_keep(h):
    """반폭 h(m), 발 자리 그대로."""
    spec = mujoco.MjSpec.from_file(R.XML21)
    d = 0.040 - h
    for s, sg in (("R", -1), ("L", 1)):
        b = spec.body(f"{s}_hip_yaw_link"); p = np.array(b.pos); p[1] = sg * h; b.pos = p
        f = spec.body(f"{s}_foot"); p = np.array(f.pos); p[1] += sg * d; f.pos = p
        for j in f.joints:          # 발목 롤 축은 다리 선 위에 남김
            q = np.array(j.pos); q[1] -= sg * d; j.pos = q
    return spec.compile()


def leg_gap_full(m, Q, sel, every=2):
    d = mujoco.MjData(m)
    gs = {s: [g for g in range(m.ngeom) if m.geom_contype[g] and m.body(m.geom_bodyid[g]).name.startswith(tuple(s + x for x in LEGS))]
          for s in "RL"}
    best = (1.0, None); ft = np.zeros(6)
    for k in np.where(sel)[0][::every]:
        d.qpos[:] = Q[k]; mujoco.mj_kinematics(m, d)
        for a in gs["R"]:
            for b in gs["L"]:
                x = mujoco.mj_geomDistance(m, d, a, b, 0.2, ft)
                if x < best[0]:
                    best = (x, (m.geom(a).name or m.body(m.geom_bodyid[a]).name, m.geom(b).name or m.body(m.geom_bodyid[b]).name))
    return float(best[0]), best[1]


def gait_one(job):
    base, h, cname = job
    set_base(base)
    m = build_keep(h); ix = R.C.Idx(m); cs = S.CASES[cname]
    t, Q, info = R.plan_gait(m, 0.080, cs["stride"], cs["Ts"], cs["Td"], S.CROUCH, S.LIFT, n_steps=14)
    sel = S.window(t, info); dt = info["dt"]
    qd, qdd = R.derivs(m, Q, dt)
    TAU, COP = R.inverse_torques(m, Q, qd, qdd, info, ix)
    out = dict(base=base, half_mm=h * 1000, case=cname, mass_g=float(m.body_subtreemass[1] * 1000),
               foot_err_max_mm=float(info["foot_err"][sel].max() * 1000), joints={})
    for jt in S.JT:
        ii = [ix.act.index(f"R_{jt}"), ix.act.index(f"L_{jt}")]
        x = TAU[sel][:, ii]
        out["joints"][jt] = dict(rms=float(np.mean([S.rms(x[:, 0]), S.rms(x[:, 1])])),
                                 max2s=float(max(S.max_win_rms(x[:, 0], dt), S.max_win_rms(x[:, 1], dt))))
    legi = [ix.act.index(f"{s}_{jt}") for s in "RL" for jt in S.JT]
    out["sum_tau2_mean"] = float(np.mean(np.sum(TAU[sel][:, legi] ** 2, axis=1)))
    ks = set(np.where(sel)[0].tolist()); mg = np.array([c[3] for c in COP if c[0] in ks])
    out["cop_outside_frac"] = float((mg < 0).mean()) if len(mg) else None
    out["leg_gap_mm"], out["leg_gap_pair"] = leg_gap_full(m, Q, sel)
    out["leg_gap_mm"] *= 1000
    # 서 있는 영점 자세(모든 관절 0)의 간격도
    z = np.zeros((1, m.nq)); z[0] = m.qpos0
    out["gap_zero_mm"] = leg_gap_full(m, z, np.array([True]))[0] * 1000
    return out


def static_one(job):
    base, h = job
    set_base(base)
    m = build_keep(h); ix = R.C.Idx(m)
    t, Q, info = R.plan_gait(m, 0.080, 0.0, 0.36, 0.14, S.CROUCH, S.LIFT, n_steps=8)
    T = info["T"]; ph = np.array(info["ph"]); r = (t - info["t0_walk"]) % T
    sel = (ph == "ss") & (np.abs(r - 0.18) < 0.036) & (t > info["t0_walk"] + 2 * T) & (t < t[-1] - 0.8 - 2 * T)
    TG = R.static_torques(m, Q, info, ix); sup = np.array(info["sup"])
    res = {}
    for jt in S.JT:
        vals = []
        for s in "RL":
            i = ix.act.index(f"{s}_{jt}"); k = sel & (sup == s); vals.append(np.abs(TG[k, i]).mean())
        res[jt] = float(np.mean(vals))
    return base, h * 1000, res


def main():
    out = dict(note="hip half width, feet kept (foot body moved outward by 40 - half)", crouch=S.CROUCH, lift=S.LIFT)
    out["git_sha"] = subprocess.run(["git", "-C", R.HERE, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    gjobs = [(b, h, c) for b in BASES for h in HALVES for c in ("v0.2_ctrl", "v0.2_rl")]
    sjobs = [(b, h) for b in BASES for h in HALVES]
    with Pool(min(40, len(gjobs) + len(sjobs))) as p:
        g = p.map_async(gait_one, gjobs); st = p.map_async(static_one, sjobs)
        out["gait"] = g.get(); out["static"] = [dict(base=a, half_mm=b, tau=c) for a, b, c in st.get()]
    json.dump(out, open(os.path.join(R.HERE, "results_hipwidth.json"), "w"), indent=1, ensure_ascii=False)
    for r in out["gait"]:
        j = r["joints"]
        print(f"{r['base']} {r['case']:10s} h{r['half_mm']:.0f} " + " ".join(f"{k[:6]}={j[k]['rms']:.3f}" for k in S.JT)
              + f" S={r['sum_tau2_mean']:.2f} cop_out={r['cop_outside_frac']:.2f} ferr={r['foot_err_max_mm']:.1f}"
              f" gap={r['leg_gap_mm']:.1f} {r['leg_gap_pair']} zero={r['gap_zero_mm']:.1f}")
    for s in out["static"]:
        print("static", s["base"], s["half_mm"], {a: round(b, 3) for a, b in s["tau"].items()})


if __name__ == "__main__":
    main()
