"""① 세워 뽑는 부품의 층 단면(판과 나란한 면) — 층마다 넓이와 굽힘 단면계수, 서보 정지 토크 1.4 N·m 가 층을 벌릴 때의 응력(v3 · v24 같은 방법)
② 2 mm 보다 얇은 살 ③ 출력 시간 어림(v3 · v24 같은 식). 입력은 출력 방향 STL. → ../out24/strength_time.json"""
import os, glob, json, numpy as np, trimesh, shapely
from scipy import ndimage
from concurrent.futures import ProcessPoolExecutor
import support as S, mass as W
V3 = "/home/kiro-ai/NAJY/Make_kirotoo/out20/PRINT_v3"; V4 = "../out24/PRINT_v4"
COS3 = ("shell", "antenna", "crest", "ear_L", "ear_R", "ear_disc", "eye", "face_plate", "head_", "lid", "mouth", "shorts", "torso_cover", "camera")
FLOW, LAYER, TL = 6.0, 0.3, 6.0        # 평균 밀어내기 6 mm³/s(0.45 × 0.3 mm, 45 mm/s), 층 0.3 mm, 층마다 움직임 · 되감기 6 s


def layers(f):
    m = trimesh.load(f, force="mesh"); m.merge_vertices(); h = m.bounds[1][2]; out = []
    for z in np.arange(10, h - 10, 2.0):
        s = m.section([0, 0, 1], [0, 0, z])
        if s is None: continue
        p2, _ = s.to_2D(to_2D=np.eye(4) + np.array([[0] * 4, [0] * 4, [0, 0, 0, -z], [0] * 4])); pg = shapely.union_all(p2.polygons_full)
        x0, y0, x1, y1 = pg.bounds; g = .25; X, Y = np.meshgrid(np.arange(x0, x1, g), np.arange(y0, y1, g)); I = shapely.contains_xy(pg, X, Y); x, y = X[I], Y[I]
        if len(x) < 50: continue
        x, y = x - x.mean(), y - y.mean(); a = len(x) * g * g
        Zx, Zy = (y ** 2).sum() * g * g / abs(y).max(), (x ** 2).sum() * g * g / abs(x).max(); out.append((z, a, min(Zx, Zy)))
    k = min(out, key=lambda r: r[2]); return dict(part=os.path.basename(f)[:-4], h=round(float(h), 1), z=float(k[0]), area=round(k[1], 0), Z=round(float(k[2]), 0), MPa=round(1400 / float(k[2]), 2))


def one(f):
    n = os.path.basename(f)[:-4]; v4 = "PRINT_v4" in f; cnt = int(n.rsplit("_x", 1)[1]) if v4 else 1; b = n.rsplit("_x", 1)[0] if v4 else n
    m = trimesh.load(f, force="mesh"); m.merge_vertices(); V = S.voxel(m); cos = b in W.COSMETIC if v4 else b.startswith(COS3) or b.endswith("shell")
    sole = "foot" in b or "adapter" in b; wall, inf = (0.8, .10) if cos else (1.2, .20)
    P = np.pad(V, 3); D = ndimage.distance_transform_edt(P)
    ext = V.sum() if sole else ((D[P] <= wall / S.H + .4 / S.H + .5) * 1.0).sum() + inf * (D[P] > wall / S.H + .4 / S.H + .5).sum()
    # 얇은 살: 지름 2 mm 공으로 연 뒤 남지 않는 덩어리
    core = ndimage.distance_transform_edt(P) > 1.9; op = ndimage.distance_transform_edt(~core) <= 1.9; th = P & ~op
    lab, k = ndimage.label(th, np.ones((3, 3, 3))); thin = []
    if k:
        sz = ndimage.sum(th, lab, range(1, k + 1)) * S.H ** 3
        for i in np.argsort(-sz)[:3]:
            q = np.argwhere(lab == i + 1); r = (q.max(0) - q.min(0) + 1) * S.H
            if sz[i] > 20 and sorted(r)[1] > 4: thin.append((round(float(sz[i]), 0), r.tolist(), (q.mean(0) * S.H - 3 * S.H + m.bounds[0]).round(0).tolist()))
    # 서포트 부피: 받침 없는 칸 아래를 다음 살이나 판까지 15 % 채움
    sup = 0.0; c = S.check(f)
    if c["support"]: sup = sum(a * z for z, a in c["worst"]) / S.H ** 3 * .15
    g = (ext + sup) * S.H ** 3; t = g / FLOW + V.shape[2] * S.H / LAYER * TL
    return dict(part=b, count=cnt, g_print=round(ext * S.H ** 3 * 1.24e-3, 1), g_sup=round(sup * S.H ** 3 * 1.24e-3, 1), hours=round(t / 3600, 2), thin=thin)


if __name__ == "__main__":
    f3 = [f for f in sorted(glob.glob(V3 + "/[1-4]*/*.stl"))]; f4 = sorted(glob.glob(V4 + "/[1-4]*/*.stl"))
    with ProcessPoolExecutor(24) as ex:
        A3, A4 = list(ex.map(one, f3)), list(ex.map(one, f4))
        st = [f for f in f3 if os.path.basename(f)[:-4] in ("R_hip_yaw_bracket", "R_hip_roll_bracket", "R_thigh_frame", "R_shank_frame", "R_ankle_bracket", "arm_R_upper_frame", "arm_R_hand_frame")] + [f for f in f4 if any(k in f for k in ("leg_", "arm_"))]
        L = list(ex.map(layers, st))
    for r in L: print(f"층 단면 {r['part']:20s} 높이 {r['h']:6.1f}  가장 약한 층 z {r['z']:.0f}: 넓이 {r['area']:.0f} mm²  단면계수 {r['Z']:.0f} mm³  1.4 N·m 에서 {r['MPa']} MPa")
    tot = {}
    for nm, A in (("v3", A3), ("v24", A4)):
        tot[nm] = dict(files=len(A), parts=sum(r["count"] for r in A), hours=round(sum(r["hours"] * r["count"] for r in A), 1), g=round(sum(r["g_print"] * r["count"] for r in A)), g_sup=round(sum(r["g_sup"] * r["count"] for r in A)))
        print(nm, tot[nm])
    for r in A4: print(f"  {r['part']:12s} ×{r['count']} {r['g_print']} g {r['hours']} 시간  얇은 살 {r['thin']}")
    print("v3 얇은 살 있는 부품", [(r["part"], r["thin"][:1]) for r in A3 if r["thin"]])
    json.dump(dict(total=tot, v3=A3, v24=A4, layer_sections=L), open("../out24/strength_time.json", "w"), ensure_ascii=False, indent=1)
