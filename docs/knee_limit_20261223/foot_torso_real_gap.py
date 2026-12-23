"""시뮬 충돌 상자가 겹칠 때(발 · 발목 · 정강이 대 몸통) 실제 형상 메시는 얼마나 떨어져 있나 — v24 오른다리.

/raid/kiro-ai/kiro_v24/venv/bin/python docs/knee_limit_20261223/foot_torso_real_gap.py   (레포 루트에서, 약 1분)
작업 범위 안에서 오른다리 관절 여섯을 무작위로 뽑아(시드 0), 학습 모델 상자의 겹친 깊이와 보이는 메시 사이 거리를 같이 잰다.
일어나기에서 실제로 나온 자세가 아니라 가능한 자세 전부에서 고른 것이다.
"""
import re
import time

import fcl
import mujoco
import numpy as np

rl = mujoco.MjModel.from_xml_path("sim/model/kitoru_v24_rl.xml"); dr = mujoco.MjData(rl)
cad = mujoco.MjModel.from_xml_path("sim/model/kitoru_v24.xml"); dc = mujoco.MjData(cad)
J = ["R_hip_yaw", "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle_pitch", "R_ankle_roll"]
text = open("robot/config/joints_v24.yaml", encoding="utf-8").read()   # 이 파이썬에는 yaml 이 없어 줄로 읽는다
LO, HI = np.array([[float(v) for v in re.search(rf"(?m:^)  {j}:\n.*?work_limit_rad: \[(.*?)\]", text, re.S).group(1).split(",")] for j in J]).T
print("작업 범위 °", dict(zip(J, np.degrees([LO, HI]).T.round(1).tolist())))
LO[2] = np.radians(35)   # 다리를 뒤로 젖힌 쪽만(앞쪽에서는 발이 몸통에 안 닿음)


def below(m, root):      # root 몸체와 그 아래 몸체 전부
    ids = {m.body(root).id}
    for b in range(m.nbody):
        if m.body_parentid[b] in ids: ids.add(b)
    return ids


def col(m, name):
    i = m.geom_dataid[name]
    V = m.mesh_vert[m.mesh_vertadr[i]:][:m.mesh_vertnum[i]].astype(float); F = m.mesh_face[m.mesh_faceadr[i]:][:m.mesh_facenum[i]].astype(int)
    b = fcl.BVHModel(); b.beginModel(len(V), len(F)); b.addSubModel(V, F); b.endModel()
    return name, fcl.CollisionObject(b)


knee_body = cad.jnt_bodyid[cad.joint("R_knee").id]
low = below(cad, knee_body)
torso = cad.body("torso").id
vis = [g for g in range(cad.ngeom) if cad.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and not cad.geom_contype[g] and not cad.mesh(cad.geom_dataid[g]).name.startswith("col_")]
LEG = [col(cad, g) for g in vis if cad.geom_bodyid[g] in low]
TOR = [col(cad, g) for g in vis if cad.geom_bodyid[g] == torso]
rlow = below(rl, rl.jnt_bodyid[rl.joint("R_knee").id])
boxes = [g for g in range(rl.ngeom) if rl.geom_bodyid[g] in rlow and rl.geom_contype[g] + rl.geom_conaffinity[g] > 0]
tb = rl.geom("torso_box").id
print("다리 메시", len(LEG), "몸통 메시", len(TOR), "다리 상자", [rl.geom(g).name for g in boxes])


def pose(m, d, q):
    mujoco.mj_resetData(m, d)
    for n, a in zip(J, q): d.qpos[m.joint(n).qposadr[0]] = a
    mujoco.mj_kinematics(m, d)


rng = np.random.default_rng(0); rows = []; t0 = time.time(); n = 0
while time.time() - t0 < 50 and len(rows) < 3000:
    q = rng.uniform(LO, HI); n += 1; pose(rl, dr, q)
    s = [mujoco.mj_geomDistance(rl, dr, g, tb, 0.05, None) for g in boxes]
    depth = -min(s) * 1000
    if not 0 < depth <= 10: continue
    pose(cad, dc, q)
    for g, o in LEG + TOR: o.setTransform(fcl.Transform(dc.geom_xmat[g].reshape(3, 3), dc.geom_xpos[g]))
    gap = 1e9
    for _, a in LEG:
        for _, b in TOR:
            if fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()): gap = 0; break
            gap = min(gap, fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult()) * 1000)
        if gap == 0: break
    rows.append((depth, gap, int(np.argmin(s)), *np.degrees(q)))
R = np.array(rows)
print("뽑은 자세", n, "상자가 0 ~ 10 mm 겹친 자세", len(R))
print("상자 겹침 mm | 자세 수 | 실제 메시도 닿은 % | 안 닿은 자세의 틈 mm 가운데 · 최대")
for a, b in ((0, 2), (2, 4), (4, 6), (6, 8), (8, 10)):
    r = R[(R[:, 0] > a) & (R[:, 0] <= b)]; f = r[r[:, 1] > 0, 1]
    print(f"{a}-{b} | {len(r)} | {100 * (r[:, 1] == 0).mean():.0f} | " + (f"{np.median(f):.1f} · {f.max():.1f}" if len(f) else "-"))
for k in np.unique(R[:, 2]).astype(int):
    r = R[R[:, 2] == k]; print(rl.geom(boxes[k]).name, len(r), f"실제도 닿음 {100 * (r[:, 1] == 0).mean():.0f} %")
