"""다시 설계 토크 비교 공용: v21_rl 변형 만들기(MjSpec, CAD 안 건드림) + 걸음 계획 역동역학.

기준 모델: sim/model/kitoru_v21_rl.xml (kitoru-rl assets/kitoru_v21/kitoru_v21_rl.xml 과 바이트 같음, 3180 g, XL430 17개).
sim/walk 의 kw_common 은 v18 이 기본이라 이 파일에서 모듈 값만 v21 로 바꿔 쓴다(kw_common 파일은 안 고침):
  XML · LOOP(closed_loop_fit_kitoru_v21.json) · Idx.legj 에서 팔꿈치 빼기(역기구학이 팔꿈치를 다리처럼 쓰지 않게).

역동역학 방법(학습 정책 안 씀): 변형마다 같은 발자국 계획 → ZMP 미리보기(LIPM) 무게중심 궤적 → 전신 역기구학(kw_ctrl.WholeBodyIK)
→ q(t) 를 Savitzky-Golay 로 매끈하게 미분 → mj_inverse(접촉 · 등식 끔, 감쇠 0) → 몸통 6자유도 나머지 힘을 디딤발 렌치로 풀어
관절 토크 τ = qfrc[관절] − J_cᵀ w. 두 발 지지는 ZMP 기준 위치 비율로 나눔(kw_ctrl.static_torque 의 aL 과 같은 생각).
"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
WALK = os.path.join(SIM, "walk")
if WALK not in sys.path:
    sys.path.insert(0, WALK)
import numpy as np
import mujoco
import kw_common as C

XML21 = os.path.join(SIM, "model", "kitoru_v21_rl.xml")
C.XML = XML21
C.LOOP = json.load(open(os.path.join(SIM, "model", "closed_loop_fit_kitoru_v21.json")))
C._B = np.radians(C.LOOP["beta_deg"]); C._A = np.radians(C.LOOP["crank_deg"])
_idx_init = C.Idx.__init__


def _idx_init21(self, m):
    _idx_init(self, m)
    self.legj = [n for n in self.legj if not n.endswith("elbow")]


C.Idx.__init__ = _idx_init21
import kw_ctrl as K          # noqa: E402  (Idx 바꾼 뒤)

# ---------------------------------------------------------------- 변형
UPPER = ("torso", "head", "nod_crank", "ears", "R_arm", "R_forearm", "L_arm", "L_forearm")
LEGEND = ("R_shank", "L_shank", "R_ankle_link", "L_ankle_link", "R_foot", "L_foot")
# 몸통 안 배터리 두 개(질량 파일 out21_arm/mass_build21_arm_light.json, 몸통 좌표 = 질량 파일 좌표, m) [설계 파일]
LB012 = (0.106, (-0.0109, 0.0, 0.2431))
JETSON_2S = (0.085, (0.0424, 0.0001, 0.2530))
# 낮은 가운데 자리: 몸통 충돌 상자(torso_box) 바닥 z 0.205 + 배터리 반 높이 약 10 mm [추정 자리]
LOW_CENTER = (-0.010, 0.0, 0.215)
# battery6000 계획(sim/walk/battery6000/sim_runs.py): 12 V 6000 mAh 250 g 등 배낭 (−117, 0, 280) mm, LB012 · Jetson 배터리 빼고 강압 15 g
BACK = (-0.117, 0.0, 0.280)
BUCK = (0.015, (-0.055, 0.0, 0.290))
SERVO_KG = 0.0652


def scale_body(spec, name, f):
    b = spec.body(name); b.mass = b.mass * f; b.fullinertia = np.asarray(b.fullinertia) * f


def mods_apply(spec, v):
    """v: dict 변형 설정. 키 — hip_half(m), upper_dkg(윗몸 빼는 kg), head_dkg, batt_low(bool), pack(None/'back'/'low'),
    seg(허벅지 · 정강이 각 늘림 m, 음수 = 줄임), legend_f(다리 끝 질량 배수), arm(armature 배수)."""
    notes = []
    if v.get("hip_half") is not None:
        for s, sg in (("R", -1), ("L", 1)):
            b = spec.body(f"{s}_hip_yaw_link"); p = np.array(b.pos); p[1] = sg * v["hip_half"]; b.pos = p
    if v.get("upper_dkg"):
        tot = sum(spec.body(n).mass for n in UPPER); f = (tot - v["upper_dkg"]) / tot
        for n in UPPER:
            scale_body(spec, n, f)
        notes.append(f"upper {tot*1000:.0f} g x {f:.4f}")
    if v.get("head_dkg"):
        b = spec.body("head"); f = (b.mass - v["head_dkg"]) / b.mass; scale_body(spec, "head", f)
        notes.append(f"head x {f:.4f}")
    t = spec.body("torso")
    if v.get("batt_low"):
        for mkg, p in (LB012, JETSON_2S):
            C.add_point_mass(t, -mkg, p)
        C.add_point_mass(t, LB012[0] + JETSON_2S[0], LOW_CENTER)
    if v.get("pack"):
        for mkg, p in (LB012, JETSON_2S):
            C.add_point_mass(t, -mkg, p)
        C.add_point_mass(t, BUCK[0], BUCK[1])
        C.add_point_mass(t, 0.250, BACK if v["pack"] == "back" else LOW_CENTER)
    if v.get("seg"):
        L = v["seg"]
        # sim/walk/speed/sp_common._seg 와 같은 생각: 무릎 · 발목 피치 서보(XL 65.2 g, 아래 축 12 mm 위)는 축과 함께 움직이고,
        # 출력 뼈대 선밀도 허벅지 0.52 · 정강이 0.63 g/mm 만큼 링크 가운데에서 더하거나 뺀다 [추정]
        for s in "RL":
            for bn, gmm in ((f"{s}_thigh", 0.52), (f"{s}_shank", 0.63)):
                b = spec.body(bn); zs = -0.095 + 0.012
                C.add_point_mass(b, -SERVO_KG, (0, 0, zs)); C.add_point_mass(b, SERVO_KG, (0, 0, zs - L))
                C.add_point_mass(b, gmm * L, (0, 0, -0.0475))
            for bn in (f"{s}_shank", f"{s}_ankle_link"):
                b = spec.body(bn); b.pos = np.array(b.pos) - [0, 0, L]
        spec.body("torso").pos = np.array(spec.body("torso").pos) + [0, 0, 2 * L]
        for k in list(spec.keys):
            spec.delete(k)
    if v.get("legend_f"):
        for n in LEGEND:
            scale_body(spec, n, v["legend_f"])
    if v.get("arm", 1.0) != 1.0:
        for j in spec.joints:
            if j.name and j.type == mujoco.mjtJoint.mjJNT_HINGE and j.name not in ("head_nod", "ear_axle"):
                j.armature = j.armature * v["arm"]
    return notes


def build(v, timestep=None):
    spec = mujoco.MjSpec.from_file(XML21)
    notes = mods_apply(spec, v)
    if timestep:
        spec.option.timestep = timestep
    m = spec.compile()
    return m, spec, notes


VARIANTS = {
    "base": dict(),
    "A_hip30": dict(hip_half=0.030),
    "B_upper-300g": dict(upper_dkg=0.300),
    "B2_head-130g": dict(head_dkg=0.130),
    "C_batt_low": dict(batt_low=True),
    "Cp_pack_back": dict(pack="back"),
    "Cp_pack_low": dict(pack="low"),
    "D_leg-20mm": dict(seg=-0.020),
    "E_legend-20%": dict(legend_f=0.8),
    "F_A+B+C": dict(hip_half=0.030, upper_dkg=0.300, batt_low=True),
    "G_A+B+C+E": dict(hip_half=0.030, upper_dkg=0.300, batt_low=True, legend_f=0.8),
    "arm_x0.5": dict(arm=0.5),
    "arm_x2": dict(arm=2.0),
    "arm_x0": dict(arm=0.0),
}


def width_of(v):
    return 2 * (v.get("hip_half") if v.get("hip_half") is not None else 0.040)


# ---------------------------------------------------------------- 질량 표
def mass_table(m):
    d = mujoco.MjData(m); d.qpos[:] = m.qpos0; mujoco.mj_forward(m, d)
    rows = [dict(body=m.body(b).name, g=float(m.body_mass[b] * 1000), com_z_mm=float(d.xipos[b][2] * 1000),
                 com_x_mm=float(d.xipos[b][0] * 1000)) for b in range(1, m.nbody)]
    tot = float(m.body_subtreemass[1]); cz = float(d.subtree_com[1][2])
    return rows, tot, cz


# ---------------------------------------------------------------- 걸음 계획 → 관절 궤적
def plan_gait(m, width, stride, Ts, Td, crouch, lift, n_steps=14, dt=0.005, iters=10, t_walk=0.5, Tinit=0.8, Tend=0.8):
    """kw_ctrl.Controller.step 의 목표 만들기를 되먹임 없이(c = c_ref, p_d = p_ref) 그대로 따라 한다. 돌려줌: t, Q(qpos), info."""
    mp = m
    ik = K.WholeBodyIK(mp); ix = ik.ix
    # v21 고관절 롤 범위가 안쪽 2° 뿐(R −25..+2°): 옆 무게 옮기기는 v18 처럼 몸통 롤을 풀어 디딤발 발목 롤로 몸을 기울여야 한다.
    # 그래서 역기구학을 「고관절 롤 없음」 방식(몸통 롤 자유, 흔드는 발 옆 무게 5)으로 쓴다.
    ik.has_roll = False
    steps = K.make_steps(n_steps, stride, width=width, ramp=2)
    plan = K.Footsteps(steps, t_walk, Ts, Td, Tinit, Tend, (-0.007, 0.0))
    q0 = mp.qpos0.copy(); q0[3:7] = [1, 0, 0, 0]
    zb = float(q0[2])
    d = ik.d; d.qpos[:] = q0; mujoco.mj_kinematics(mp, d); mujoco.mj_comPos(mp, d)
    foot0 = {s: d.xpos[ix.foot[s]].copy() for s in "RL"}; com0 = d.subtree_com[ix.torso].copy()
    for s in "RL":
        q0[ix.qadr[f"{s}_hip_pitch"]] = -0.1; q0[ix.qadr[f"{s}_knee"]] = 0.2; q0[ix.qadr[f"{s}_ankle_pitch"]] = -0.1
    q = q0
    aux = {"nod_crank": C.crank_for_head(0.0), "R_arm_swing": 0.0, "L_arm_swing": 0.0, "R_elbow": 0.0, "L_elbow": 0.0}
    ik.set_aux(q, aux)
    # 시작 자세: 두 발 그 자리, 무게중심 그대로, 웅크림
    tgt0 = dict(feet={s: (foot0[s], 0.0, np.full(3, 100.0), 100.0) for s in "RL"}, com=com0[:2], wcom=10.0,
                pitch=0.0, yaw=0.0, wori=10.0, z=zb - crouch, wz=3.0)
    q = ik.solve(q, tgt0, iters=80)
    zc = com0[2] - crouch
    pre = K.Preview(dt, zc); pre.reset(com0[:2])
    T_plan = t_walk + Tinit + (plan.n - 2) * (Ts + Td) + Tend
    n = int(T_plan / dt)
    z_foot = foot0["R"][2]
    Q = np.zeros((n, mp.nq)); info = dict(ph=[], sup=[], aL=[], p_ref=np.zeros((n, 2)), foot_err=np.zeros(n))
    swing_i = None; swing_start = None
    for k in range(n):
        t = k * dt
        fut = np.array([plan.zmp(t + j * dt) for j in range(pre.N)])
        c_ref, cd_ref, cdd_ref, p_ref = pre.step(fut)
        ph = plan.phase(t)
        feet = {}
        if ph[0] in ("pre", "ds", "end"):
            if ph[0] == "pre" or (ph[0] == "ds" and ph[1] == 1):
                si = {"R": 0 if plan.steps[0]["side"] == "R" else 1, "L": 1 if plan.steps[0]["side"] == "R" else 0}
            elif ph[0] == "ds":
                kk = ph[1]; si = {plan.steps[kk]["side"]: kk, plan.steps[kk - 1]["side"]: kk - 1}
            else:
                nn = plan.n; si = {plan.steps[nn - 1]["side"]: nn - 1, plan.steps[nn - 2]["side"]: nn - 2}
            for s in "RL":
                st = plan.steps[si[s]]
                feet[s] = (np.array([*st["pos"], z_foot]), st["yaw"], np.array([100, 10, 100.0]), 100)
            cR, cL = plan.center(si["R"]), plan.center(si["L"]); Lv = cL - cR
            aL = float(np.clip((p_ref - cR) @ Lv / max(Lv @ Lv, 1e-9), 0, 1))
            info["ph"].append("ds"); info["sup"].append("RL"); info["aL"].append(aL)
        else:
            i, s = ph[1], ph[2]
            sw = plan.steps[i]["side"]; stn = plan.steps[i - 1]
            if swing_i != i:
                swing_i = i; prev = plan.steps[i - 2]; swing_start = (prev["pos"].copy(), prev["yaw"])
            p0, y0 = swing_start; tg = plan.steps[i]; a = K.mjerk(s)
            pos = p0 + (tg["pos"] - p0) * a
            z = z_foot + lift * (1 - math.cos(2 * math.pi * s)) / 2
            feet[stn["side"]] = (np.array([*stn["pos"], z_foot]), stn["yaw"], np.full(3, 100.0), 100)
            feet[sw] = (np.array([*pos, z]), y0 + (tg["yaw"] - y0) * a, np.array([50, 5, 50.0]), 50)
            info["ph"].append("ss"); info["sup"].append(stn["side"]); info["aL"].append(1.0 if stn["side"] == "L" else 0.0)
        tgt = dict(feet=feet, com=c_ref, wcom=10.0, pitch=0.0, yaw=0.5 * (feet["R"][1] + feet["L"][1]), wori=10.0,
                   z=zb - crouch, wz=3.0)
        ik.set_aux(q, aux)
        q = ik.solve(q, tgt, iters=iters)
        Q[k] = q
        d.qpos[:] = q; mujoco.mj_kinematics(mp, d)
        info["foot_err"][k] = max(np.linalg.norm(feet[s][0] - d.xpos[ix.foot[s]]) for s in "RL")
        info["p_ref"][k] = p_ref
    info["plan"] = plan; info["t0_walk"] = t_walk + Tinit; info["T"] = Ts + Td; info["dt"] = dt
    info["steps"] = steps
    return np.arange(n) * dt, Q, info


def derivs(m, Q, dt, win=11, poly=3):
    """qpos 열 → (매끈한 qpos 는 그대로, qvel, qacc). 일반 좌표 변위를 누적해 Savitzky-Golay 미분."""
    from scipy.signal import savgol_filter
    n = len(Q); V = np.zeros((n - 1, m.nv))
    for k in range(n - 1):
        mujoco.mj_differentiatePos(m, V[k], dt, Q[k], Q[k + 1])
    X = np.vstack([np.zeros(m.nv), np.cumsum(V * dt, axis=0)])
    qd = savgol_filter(X, win, poly, deriv=1, delta=dt, axis=0)
    qdd = savgol_filter(X, win, poly, deriv=2, delta=dt, axis=0)
    return qd, qdd


def inverse_torques(m, Q, qd, qdd, info, ix):
    """관절 토크(감쇠 0) 열과 디딤발 압력중심 정보를 돌려준다."""
    m.dof_damping[:] = 0.0
    m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT) | int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    d = mujoco.MjData(m)
    n = len(Q); jac_p = np.zeros((3, m.nv)); jac_r = np.zeros((3, m.nv))
    act_dof = np.array([ix.vadr[j] for j in ix.act_j])
    TAU = np.zeros((n, m.nu)); COP = []
    for k in range(n):
        d.qpos[:] = Q[k]; d.qvel[:] = qd[k]; d.qacc[:] = qdd[k]
        mujoco.mj_inverse(m, d)
        f = d.qfrc_inverse.copy()
        sup = info["sup"][k]; aL = info["aL"][k]
        Js = {}
        for s in "RL":
            b = ix.foot[s]
            mujoco.mj_jacBody(m, d, jac_p, jac_r, b)
            Js[s] = np.vstack([jac_p, jac_r]).copy()
        if sup in ("R", "L"):
            A = Js[sup][:, :6].T; w = {sup: np.linalg.solve(A, f[:6])}
        else:
            wR, wL = max(1 - aL, 1e-3), max(aL, 1e-3)
            A = np.hstack([Js["R"][:, :6].T, Js["L"][:, :6].T]); W = np.diag([wR] * 6 + [wL] * 6)
            x = W @ A.T @ np.linalg.solve(A @ W @ A.T, f[:6]); w = {"R": x[:6], "L": x[6:]}
        tau = f.copy()
        for s, ws in w.items():
            tau -= Js[s].T @ ws
        TAU[k] = tau[act_dof]
        if sup in ("R", "L"):
            ws = w[sup]; o = d.xpos[ix.foot[sup]]; F, M = ws[:3], ws[3:]
            if F[2] > 1e-6:
                h = o[2]; rx = (M[1] + h * F[0]) / F[2]; ry = (h * F[1] - M[0]) / F[2]
                cop = o[:2] - np.array([rx, ry])
                # 디딤발 패드 볼록 껍질까지 거리(+ 안쪽)
                pads = np.array([d.geom_xpos[g][:2] for g in ix.pads[sup]])
                r = m.geom_size[ix.pads[sup][0]][0]
                COP.append((k, sup, cop, hull_margin(pads, r, cop), F[2]))
            else:
                COP.append((k, sup, None, -1.0, F[2]))
    return TAU, COP


def hull_margin(pts, r, p):
    from scipy.spatial import ConvexHull
    P = np.vstack([c + r * np.array([math.cos(t), math.sin(t)]) for c in pts for t in np.linspace(0, 2 * math.pi, 12, endpoint=False)])
    h = ConvexHull(P); eq = h.equations
    return float((-(eq[:, :2] @ p + eq[:, 2])).min())


def static_torques(m, Q, info, ix):
    """같은 자세 · 같은 렌즈 나누기에서 속도 · 가속도 0(중력 몫만)."""
    z = np.zeros((len(Q), m.nv))
    return inverse_torques(m, Q, z, z, info, ix)[0]
