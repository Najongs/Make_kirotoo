"""서포트 · 깊은 홈 검사 — v3 와 v24 를 같은 잣대로. 출력 방향 그대로인 STL(판 z=0).
층마다 아래층이 45° 안에서 받치지 않는 칸을 모아, 양쪽이 붙은 다리 놓기는 폭 10 mm, 한쪽 붙은 턱은 1.5 mm 까지 봐준다.
나머지 넓이(mm²)가 서포트가 필요한 면. printcheck.py 는 다리 놓기 30 · 턱 3 을 봐줘서 실제 슬라이서보다 느슨하다."""
import sys, os, json, glob, numpy as np, trimesh
from scipy import ndimage
from concurrent.futures import ProcessPoolExecutor
H, BRIDGE, CANT, LIMIT = 0.5, 10.0, 1.5, 12.0

def voxel(m):
    lo, hi = m.bounds
    nx, ny = [int(np.ceil((hi[i] - lo[i]) / H)) + 2 for i in (0, 1)]
    nz = max(1, int(round((hi[2] - lo[2]) / H)))
    import shapely
    xs = lo[0] - H / 2 + H * np.arange(nx); ys = lo[1] - H / 2 + H * np.arange(ny)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    V = np.zeros((nx, ny, nz), bool)
    zs = lo[2] + H * (np.arange(nz) + 0.5)
    secs = m.section_multiplane([0, 0, 0], [0, 0, 1], zs)
    for k, s in enumerate(secs):
        if s is None: continue
        T = s.metadata.get("to_3D", np.eye(4))
        for pg in s.polygons_full:
            pg = shapely.affinity.affine_transform(pg, [T[0, 0], T[0, 1], T[1, 0], T[1, 1], T[0, 3], T[1, 3]])
            x0, y0, x1, y1 = pg.bounds
            i0, i1 = np.searchsorted(xs, [x0, x1]); j0, j1 = np.searchsorted(ys, [y0, y1])
            if i1 > i0 and j1 > j0:
                V[i0:i1, j0:j1, k] |= shapely.contains_xy(pg, X[i0:i1, j0:j1], Y[i0:i1, j0:j1])
    return V

def check(f):
    import shapely, shapely.affinity
    m = trimesh.load(f, force="mesh"); V = voxel(m); st = np.ones((3, 3), bool)
    need, worst = 0.0, []
    for k in range(1, V.shape[2]):
        cur, bel = V[:, :, k], V[:, :, k - 1]
        sup = ndimage.binary_dilation(bel, st); un = cur & ~sup
        if not un.any(): continue
        lab, n = ndimage.label(un, st); good = cur & sup
        dist = ndimage.distance_transform_edt(un) * H
        for i, sl in enumerate(ndimage.find_objects(lab), 1):
            sl = tuple(slice(max(0, s.start - 12), s.stop + 12) for s in sl)
            comp = lab[sl] == i; ring = ndimage.binary_dilation(comp, st) & good[sl]
            _, na = ndimage.label(ring, st)
            reach = ndimage.distance_transform_edt(~ring) * H if ring.any() else np.full(comp.shape, 99.0)
            if reach[comp].max() <= CANT: continue
            if na >= 2 and dist[sl][comp].max() <= BRIDGE / 2: continue
            if na == 1 and ring.sum() * H > 0 and dist[sl][comp].max() <= BRIDGE / 2 and ndimage.binary_fill_holes(ring | comp).sum() == (ring | comp).sum() and ring.sum() >= 0.9 * (ndimage.binary_dilation(comp, st) & ~comp).sum():
                continue                                   # 사방이 붙은 작은 천장
            a = comp.sum() * H * H
            if a < 1.0: continue
            need += a; worst.append((round((k) * H, 1), round(a, 1)))
    worst.sort(key=lambda t: -t[1])
    return dict(part=os.path.basename(f)[:-4], need=round(need, 1), support=bool(need > LIMIT), worst=worst[:4],
                size=(m.bounds[1] - m.bounds[0]).round(1).tolist(), cm3=round(m.volume / 1000, 2), tight=bool(m.is_watertight))

if __name__ == "__main__":
    fs = sorted(glob.glob(sys.argv[1], recursive=True))
    with ProcessPoolExecutor(24) as ex: R = list(ex.map(check, fs))
    for r in R: print(f"{r['part']:26s} 서포트 {r['need']:7.1f} {'필요' if r['support'] else '  - '} {r['size']} {r['cm3']:7.2f} cm3 닫힘 {r['tight']} {r['worst']}")
    print("서포트 필요한 부품", sum(r["support"] for r in R), "/", len(R), " 넓이 합", round(sum(r["need"] for r in R)), "부피 합", round(sum(r["cm3"] for r in R), 1))
    if len(sys.argv) > 2: json.dump(R, open(sys.argv[2], "w"), ensure_ascii=False, indent=1)
