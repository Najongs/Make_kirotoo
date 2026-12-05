"""설계 변형별 걷기 관절 토크(계획 걸음 역동역학) · 정적 한 발 지지 토크 · 걸음 길이 한계 · 발 사이 간격.
python run_study.py → results.json (CPU, 약 수 분)"""
import sys, os, json, math, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import mujoco
import rd_common as R
from multiprocessing import Pool

JT = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
CROUCH, LIFT = 0.025, 0.012           # run_tests.BASE 높이(kw_sim.DEFAULT 웅크림 15 mm 는 보폭 0.1 m 에서 발이 35 mm 못 닿음)
CASES = {
    "v0.2_ctrl": dict(stride=0.10, Ts=0.36, Td=0.14),     # kw_sim.DEFAULT 박자 0.5 s/걸음, 0.2 m/s
    "v0.2_rl": dict(stride=0.08, Ts=0.30, Td=0.10),       # 강화학습 걷기 박자(약 2.5 걸음/s), 0.2 m/s
    "v0.3_rl": dict(stride=0.12, Ts=0.30, Td=0.10),       # 같은 박자 0.3 m/s
}


def window(t, info):
    T = info["T"]; return (t >= info["t0_walk"] + 3 * T) & (t <= t[-1] - 0.8 - 3 * T)


def rms(x):
    return float(np.sqrt(np.mean(x ** 2)))


def max_win_rms(x, dt, w=2.0):
    n = int(w / dt)
    if len(x) < n:
        return rms(x)
    c = np.concatenate([[0], np.cumsum(x ** 2)])
    return float(np.sqrt(((c[n:] - c[:-n]) / n).max()))


def leg_gap(m, Q, sel, every=4):
    """걸음 동안 오른 다리(정강이 · 발목 · 발) 충돌 geom 과 왼 다리 것 사이 가장 짧은 거리(m)."""
    d = mujoco.MjData(m)
    gs = {s: [g for g in range(m.ngeom) if m.geom_contype[g] and m.body(m.geom_bodyid[g]).name.startswith((f"{s}_shank", f"{s}_ankle", f"{s}_foot"))]
          for s in "RL"}
    best = 1.0; ft = np.zeros(6)
    for k in np.where(sel)[0][::every]:
        d.qpos[:] = Q[k]; mujoco.mj_kinematics(m, d)
        for a in gs["R"]:
            for b in gs["L"]:
                best = min(best, mujoco.mj_geomDistance(m, d, a, b, 0.2, ft))
    return float(best)


def gait_one(job):
    vname, cname = job
    v = R.VARIANTS[vname]; cs = CASES[cname]
    m, _, notes = R.build(v)
    ix = R.C.Idx(m)
    t, Q, info = R.plan_gait(m, R.width_of(v), cs["stride"], cs["Ts"], cs["Td"], CROUCH, LIFT, n_steps=14)
    sel = window(t, info); dt = info["dt"]
    qd, qdd = R.derivs(m, Q, dt)
    arm = np.array([m.dof_armature[ix.vadr[j]] for j in ix.act_j])
    TAU, COP = R.inverse_torques(m, Q, qd, qdd, info, ix)
    TG = R.static_torques(m, Q, info, ix)
    act = ix.act
    A_dd = np.array([qdd[:, ix.vadr[j]] for j in ix.act_j]).T * arm          # 회전자 관성 몫 a·q̈
    out = dict(variant=vname, case=cname, notes=notes, mass_g=float(m.body_subtreemass[1] * 1000),
               foot_err_max_mm=float(info["foot_err"][sel].max() * 1000), joints={})
    for jt in JT:
        ii = [act.index(f"R_{jt}"), act.index(f"L_{jt}")]
        x = TAU[sel][:, ii]; g = TG[sel][:, ii]; a = A_dd[sel][:, ii]; li = x - g - a
        out["joints"][jt] = dict(rms=float(np.mean([rms(x[:, 0]), rms(x[:, 1])])),
                                 rms_R=rms(x[:, 0]), rms_L=rms(x[:, 1]),
                                 max2s=float(max(max_win_rms(x[:, 0], dt), max_win_rms(x[:, 1], dt))),
                                 mean=float(np.mean(x)), std=float(np.mean([x[:, 0].std(), x[:, 1].std()])),
                                 grav_rms=float(np.mean([rms(g[:, 0]), rms(g[:, 1])])),
                                 arm_rms=float(np.mean([rms(a[:, 0]), rms(a[:, 1])])),
                                 link_rms=float(np.mean([rms(li[:, 0]), rms(li[:, 1])])))
    legi = [act.index(f"{s}_{jt}") for s in "RL" for jt in JT]
    out["sum_tau2_mean"] = float(np.mean(np.sum(TAU[sel][:, legi] ** 2, axis=1)))
    out["top_joint"] = max(out["joints"].items(), key=lambda kv: kv[1]["rms"])[0]
    ks = set(np.where(sel)[0].tolist())
    mg = np.array([c[3] for c in COP if c[0] in ks])
    out["cop_outside_frac"] = float((mg < 0).mean()) if len(mg) else None
    out["cop_margin_min_mm"] = float(mg.min() * 1000) if len(mg) else None
    out["step_len_m"] = cs["stride"]; out["speed_mps"] = cs["stride"] / (cs["Ts"] + cs["Td"])
    out["leg_gap_mm"] = leg_gap(m, Q, sel) * 1000
    return out


def static_one(vname):
    """정적 한 발 지지: 제자리 걸음(보폭 0) 계획의 한 발 지지 가운데 자세들(±10 %)에서 속도 · 가속도 0, 몸무게 전부 디딤발."""
    v = R.VARIANTS[vname]
    m, _, _ = R.build(v); ix = R.C.Idx(m)
    t, Q, info = R.plan_gait(m, R.width_of(v), 0.0, 0.36, 0.14, CROUCH, LIFT, n_steps=8)
    T = info["T"]; ph = np.array(info["ph"])
    r = (t - info["t0_walk"]) % T
    sel = (ph == "ss") & (np.abs(r - 0.18) < 0.036) & (t > info["t0_walk"] + 2 * T) & (t < t[-1] - 0.8 - 2 * T)
    TG = R.static_torques(m, Q, info, ix)
    sup = np.array(info["sup"])
    res = {}
    for jt in JT:
        vals = []
        for s in "RL":
            i = ix.act.index(f"{s}_{jt}"); k = sel & (sup == s)
            vals.append(np.abs(TG[k, i]).mean())
        res[jt] = float(np.mean(vals))
    # 몸통 기울기(이 걸음 방식의 옆 무게 옮기기)
    d = mujoco.MjData(m); rolls = []
    for k in np.where(sel)[0]:
        d.qpos[:] = Q[k]; mujoco.mj_kinematics(m, d)
        rolls.append(abs(math.degrees(R.K.rpy_of(d.xmat[ix.torso].reshape(3, 3))[2])))
    return vname, res, float(np.mean(rolls))


def reach_one(job):
    vname, stride = job
    v = R.VARIANTS[vname]; m, _, _ = R.build(v)
    t, Q, info = R.plan_gait(m, R.width_of(v), stride, 0.36, 0.14, CROUCH, LIFT, n_steps=8)
    return vname, stride, float(info["foot_err"][window(t, info)].max() * 1000)


def main():
    out = dict(model=R.XML21, crouch=CROUCH, lift=LIFT, cases=CASES)
    out["git_sha"] = subprocess.run(["git", "-C", R.HERE, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    m, _, _ = R.build({})
    rows, tot, cz = R.mass_table(m)
    out["mass_table"] = dict(rows=rows, total_g=tot * 1000, com_z_mm=cz * 1000)
    vn = list(R.VARIANTS)
    gjobs = [(v, c) for c in CASES for v in vn if c == "v0.2_ctrl" or v in ("base", "A_hip30", "B_upper-300g", "D_leg-20mm",
                                                                                 "E_legend-20%", "F_A+B+C", "G_A+B+C+E", "arm_x0.5", "arm_x2", "arm_x0", "C_batt_low", "B2_head-130g")]
    rjobs = [(v, s) for v in ("base", "D_leg-20mm", "A_hip30") for s in (0.10, 0.11, 0.12, 0.13, 0.14)]
    with Pool(40) as p:
        g = p.map_async(gait_one, gjobs); st = p.map_async(static_one, vn); rc = p.map_async(reach_one, rjobs)
        out["gait"] = g.get(); out["static"] = {a: dict(tau=b, torso_roll_deg=c) for a, b, c in st.get()}
        out["reach"] = [dict(variant=a, stride=b, foot_err_max_mm=c) for a, b, c in rc.get()]
    json.dump(out, open(os.path.join(R.HERE, "results.json"), "w"), indent=1, ensure_ascii=False)
    for r in out["gait"]:
        j = r["joints"]
        print(f"{r['case']:10s} {r['variant']:14s} " + " ".join(f"{k[:6]}={j[k]['rms']:.2f}" for k in JT)
              + f" top={r['top_joint']} S={r['sum_tau2_mean']:.2f} cop_out={r['cop_outside_frac']:.2f} ferr={r['foot_err_max_mm']:.1f} gap={r['leg_gap_mm']:.0f}")
    for k, s in out["static"].items():
        print("static", k, {a: round(b, 3) for a, b in s["tau"].items()}, round(s["torso_roll_deg"], 1))
    for r in out["reach"]:
        print("reach", r)


if __name__ == "__main__":
    main()
