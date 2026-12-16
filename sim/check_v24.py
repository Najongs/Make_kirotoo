"""v24 시뮬 확인: ① 0 자세에서 부품끼리 닿는 것 없음 ② 관절마다 시뮬 한계 끝까지 움직여도 강화학습용 상자가 안 닿음(형상이 닿는 각과 나란히)
③ 바닥에 3초 서 있기 ④ 무릎 굽힌 자세로 3초 — 위치 게인 6.4(모델 값)로는 v23 도 v24 도 1.2초 만에 넘어지고(균형 제어 없음), 20 이면 둘 다 선다. 여기는 20. 실행: python sim/check_v24.py → sim/model/check_v24.json"""
import os, json, math, numpy as np, mujoco
H = os.path.dirname(os.path.abspath(__file__)); out = {}
for fn in ("kitoru_v24.xml", "kitoru_v24_rl.xml"):
    m = mujoco.MjModel.from_xml_path(os.path.join(H, "model", fn)); d = mujoco.MjData(m); R = {}
    gn = lambda g: m.geom(g).name or f"g{g}"; fl = m.geom("floor").id

    def self_hits(q):
        mujoco.mj_resetDataKeyframe(m, d, 0); d.qpos[2] += 0.5
        for j, a in q.items(): d.qpos[m.joint(j).qposadr[0]] = math.radians(a)
        mujoco.mj_forward(m, d); return sorted({(gn(c.geom1), gn(c.geom2)) for c in d.contact[:d.ncon] if c.dist < -1e-4})
    R["zero"] = self_hits({}); names = [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] == 3]; fc = {}
    for j in names:
        lo, hi = np.degrees(m.joint(j).range); r = []
        for s, e in ((-1, lo), (1, hi)):
            a = 0.0
            while abs(a) < 150 and not self_hits({j: a}): a += s
            r.append([None if abs(a) >= 150 else a, round(float(e), 1), self_hits({j: a})[:1] if abs(a) < 150 else []])
        if j[0] != "L": fc[j] = r
    R["first_contact"] = fc

    def stand(q):
        m.actuator_gainprm[:, 0] = 20.0; m.actuator_biasprm[:, 1] = -20.0; mujoco.mj_resetDataKeyframe(m, d, 0)
        for j, a in q.items(): d.qpos[m.joint(j).qposadr[0]] = math.radians(a); d.ctrl[m.actuator(j).id] = math.radians(a)
        mujoco.mj_forward(m, d); d.qpos[2] -= min(d.geom_xpos[g][2] for g in range(m.ngeom) if "_pad" in gn(g)) - (0.003 if "rl" not in fn else 0.005); z0 = None
        while d.time < 3: mujoco.mj_step(m, d)
        up = d.body("torso").xmat.reshape(3, 3)[2, 2]
        return dict(tilt_deg=round(math.degrees(math.acos(min(1, up))), 2), max_torque=round(float(abs(d.actuator_force).max()), 3), ncon=int(d.ncon), speed=round(float(abs(d.qvel).max()), 4))
    R["stand_0"] = stand({}); cr = {}
    for S in "RL": cr.update({f"{S}_hip_pitch": -25, f"{S}_knee": 50, f"{S}_ankle_pitch": -25})
    R["stand_crouch"] = stand(cr); out[fn] = R
    print(fn, "0 자세 닿음", R["zero"], "\n  서 있기", R["stand_0"], "\n  굽혀 서기", R["stand_crouch"])
    for j, r in fc.items(): print(f"  {j:14s} −{r[0]}  +{r[1]}")
json.dump(out, open(os.path.join(H, "model", "check_v24.json"), "w"), ensure_ascii=False, indent=1)
