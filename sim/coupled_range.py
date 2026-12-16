"""두 관절이 같이 움직일 때 처음 닿는 각을 v23 · v24 에 똑같이 잰다(보이는 메시, 0.25°). → sim/model/coupled_range_v23_v24.json"""
import json, numpy as np, mujoco, fcl, sys
CASES = [("무릎, 고관절 0", "R_knee", 1, {}), ("무릎, 고관절 −110", "R_knee", 1, {"R_hip_pitch": -110}), ("무릎, 고관절 −60", "R_knee", 1, {"R_hip_pitch": -60}), ("무릎, 고관절 +30", "R_knee", 1, {"R_hip_pitch": 30}), ("무릎, 고관절 +60", "R_knee", 1, {"R_hip_pitch": 60}),
         ("어깨 −, 팔꿈치 −90", "R_arm_swing", -1, {"R_elbow": -90}), ("어깨 +, 팔꿈치 −90", "R_arm_swing", 1, {"R_elbow": -90}), ("어깨 −, 팔꿈치 +90", "R_arm_swing", -1, {"R_elbow": 90}), ("어깨 +, 팔꿈치 +90", "R_arm_swing", 1, {"R_elbow": 90}),
         ("고관절 롤 바깥", "R_hip_roll", -1, {}), ("고관절 롤 안", "R_hip_roll", 1, {}), ("팔꿈치 +", "R_elbow", 1, {}), ("어깨 −", "R_arm_swing", -1, {}), ("어깨 +", "R_arm_swing", 1, {}), ("요 −", "R_hip_yaw", -1, {}), ("요 +", "R_hip_yaw", 1, {}), ("끄덕임 −", "head_nod", -1, {}), ("끄덕임 +", "head_nod", 1, {})]


def load(x):
    m = mujoco.MjModel.from_xml_path(x); d = mujoco.MjData(m); G = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_contype[g] or m.mesh(m.geom_dataid[g]).name.startswith("col_"): continue
        i = m.geom_dataid[g]; V = m.mesh_vert[m.mesh_vertadr[i]:][:m.mesh_vertnum[i]]; F = m.mesh_face[m.mesh_faceadr[i]:][:m.mesh_facenum[i]]
        b = fcl.BVHModel(); b.beginModel(len(V), len(F)); b.addSubModel(V.astype(float), F.astype(int)); b.endModel(); G.append((g, int(m.geom_bodyid[g]), m.mesh(i).name, fcl.CollisionObject(b)))
    return m, d, G


def hits(m, d, G, q):
    mujoco.mj_resetData(m, d)
    for k, v in q.items(): d.qpos[m.joint(k).qposadr[0]] = np.radians(v)
    mujoco.mj_forward(m, d); out = set()
    for g, _, _, o in G: o.setTransform(fcl.Transform(d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]))
    for a in range(len(G)):
        for b in range(a + 1, len(G)):
            if G[a][1] != G[b][1] and fcl.collide(G[a][3], G[b][3], fcl.CollisionRequest(), fcl.CollisionResult()): out.add((a, b))
    return out


R = {}
for v, x in (("v23", "sim/model/kitoru_v23.xml"), ("v24", "sim/model/kitoru_v24.xml")):
    m, d, G = load(x); base = hits(m, d, G, {}); names = [m.joint(j).name for j in range(m.njnt)]; print(v, "부품", len(G), "0 자세에서 닿은 짝(뺌)", len(base))
    J = lambda n: next(k for k in names if k == n or k.startswith(n))
    for nm, j, s, o in CASES:
        o = {J(k): a for k, a in o.items()}; pre = hits(m, d, G, o) - base; lo, hit = None, None
        for st, n in ((5, 30), (.25, 25)):
            a0 = 0 if lo is None else lo
            for k in range(1, n):
                h = hits(m, d, G, {**o, J(j): s * (a0 + k * st)}) - base - pre
                if h: lo = a0 + (k - 1) * st; hit = [(G[a][2], G[b][2]) for a, b in h][:2]; break
            else: lo = a0 + (n - 1) * st
        R.setdefault(nm, {})[v] = dict(deg=s * lo, hit=hit, already=[(G[a][2], G[b][2]) for a, b in pre][:2]); print(" ", nm, s * lo, hit, "이미 닿음" if pre else "", flush=True)
json.dump(R, open("sim/model/coupled_range_v23_v24.json", "w"), ensure_ascii=False, indent=1)
