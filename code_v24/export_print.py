"""출력 묶음 PRINT_v4: 부품마다 출력 방향으로 돌려 판 z=0 · 가운데에 놓은 STEP 과 STL → ../out24/PRINT_v4/<묶음>/<이름>_x<개수>.stp|stl.
조립 3D: ../out24/kiro_v24_assembly.stp (부품 · 서보 · 전장품, 색). 실행: python export_print.py [--asm]"""
import os, sys, math, json, numpy as np, trimesh
from concurrent.futures import ProcessPoolExecutor
import model as M
OUT = os.path.join(M.HERE, "..", "out24", "PRINT_v4")
GROUP = {"1_다리": dict(leg_yaw=2, leg_roll=2, leg_link=4, leg_ankle=2, foot_R=1, foot_L=1),
         "2_몸통": dict(pelvis=1, hatch=1, tray=1, chest=1, back_panel=1, deck=1),
         "3_머리": dict(head_shell=1, face=1, face_back=1, ear=2), "4_팔": dict(arm_upper=2, arm_fore=2), "5_베어링_대신_부시": dict(bushing_6805=2)}
TURN = {"head_shell": 45.0}                       # 판 위에서 더 돌릴 각(220 판에 넣으려고)


def bed(n, mesh):
    """설계 좌표 → 출력 자리 4×4."""
    R = trimesh.geometry.align_vectors(np.array(M.print_up()[n], float), [0, 0, 1])
    if n in TURN: ang = math.radians(TURN[n])
    else:                                          # 판에 닿는 네모가 축에 나란하게(가장 작은 네모)
        import shapely.geometry as sg
        rc = np.array(sg.MultiPoint(trimesh.transform_points(mesh.vertices, R)[:, :2]).minimum_rotated_rectangle.exterior.coords); e = rc[1] - rc[0]
        ang = -math.atan2(e[1], e[0])
        if np.linalg.norm(rc[1] - rc[0]) < np.linalg.norm(rc[2] - rc[1]): ang += math.pi / 2
    R = trimesh.transformations.rotation_matrix(ang, [0, 0, 1]) @ R
    v = trimesh.transform_points(mesh.vertices, R); lo, hi = v.min(0), v.max(0); R[:3, 3] -= [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]
    return R


def loc(T):
    from build123d import Location
    from OCP.gp import gp_Trsf
    t = gp_Trsf(); t.SetValues(*[float(x) for x in T[:3, :4].ravel()]); from OCP.TopLoc import TopLoc_Location
    return Location(TopLoc_Location(t))


def one(a):
    g, n, k = a; from build123d import export_stl, export_step
    s = M.part_fns()[n](); R = bed(n, M.to_mesh(s)); q = s.moved(loc(R)); d = os.path.join(OUT, g); os.makedirs(d, exist_ok=True)
    f = os.path.join(d, f"{n}_x{k}"); export_step(q, f + ".stp")
    for tol in (0.03, 0.035, 0.025, 0.04, 0.05):                 # 닫힌 메시가 나오는 곱기를 고름
        export_stl(q, f + ".stl", tolerance=tol, angular_tolerance=0.15 if tol < .05 else 0.25); m = trimesh.load(f + ".stl", force="mesh"); m.merge_vertices()
        if m.is_watertight: break
    if not m.is_watertight:                                       # 돌린 뒤 틈이 생기면 설계 자리 메시를 돌려 씀
        m = M.to_mesh(s); m.apply_transform(R); m.export(f + ".stl"); m = trimesh.load(f + ".stl", force="mesh"); m.merge_vertices(digits_vertex=4)
    return dict(group=g, part=n, count=k, size=(m.bounds[1] - m.bounds[0]).round(1).tolist(), z0=round(float(m.bounds[0][2]), 3), cm3=round(m.volume / 1000, 2),
                step_cm3=round(s.volume / 1000, 2), tight=bool(m.is_watertight), bodies=int(m.body_count), contact_mm2=round(float(m.area_faces[(m.face_normals[:, 2] < -.99) & (m.triangles[:, :, 2].max(1) < .05)].sum()), 0))


def assembly():
    from build123d import Compound, Color, export_step
    import hardware
    F = M.part_fns(); S = {}; kids = []
    for n, ln, T in M.placements():
        if n not in S: S[n] = F[n]()
        q = S[n].moved(loc(T)); q.label = f"{ln}.{n}"; q.color = Color(*(M.SHANK_COLOR if ln.endswith("shank") else M.COLOR[n])); kids.append(q)
    for n, (b, h, f) in M.servo_frames().items():
        for nm, s, c in ((f"servo_{n}", f.body(), "servo"), (f"horn_{n}", f.horn(), "horn"), (f"idler_{n}", f.idler(), "horn")):
            q = s.moved(loc(np.eye(4))); q.label = nm; q.color = Color(*M.COLOR[c]); kids.append(q)
    for n, (ln, s, g) in hardware.HW.items():
        q = s.moved(loc(np.eye(4))); q.label = n; q.color = Color(*M.COLOR["steel" if "bearing" in n else "elec"]); kids.append(q)
    export_step(Compound(label="kiro_v24", children=kids), os.path.join(OUT, "..", "kiro_v24_assembly.stp")); print("조립 STEP", len(kids), "개")


if __name__ == "__main__":
    if "--asm" in sys.argv: assembly(); sys.exit()
    with ProcessPoolExecutor(16) as ex: R = list(ex.map(one, [(g, n, k) for g, d in GROUP.items() for n, k in d.items()]))
    for r in R: print(f"{r['group']:10s} {r['part']:12s} ×{r['count']} {r['size']} {r['cm3']} cm3 (STEP {r['step_cm3']}) 닫힘 {r['tight']} 덩어리 {r['bodies']} 판에 닿는 넓이 {r['contact_mm2']:.0f}", "" if max(r["size"]) <= 220 else "!! 220 넘음")
    json.dump(R, open(os.path.join(OUT, "parts.json"), "w"), ensure_ascii=False, indent=1)
