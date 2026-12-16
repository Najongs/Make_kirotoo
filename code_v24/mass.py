"""링크 질량 · 무게중심 · 관성 — v23 과 같은 방법(code_v17/mass_props.py 'light'): 복셀 0.5 mm, 벽 1.2 + 0.4 꽉 채움,
속 20 %(구조) / 벽 0.8 · 속 10 %(겉모양), 발판 100 %. 서보 65.2 g · 혼 4 g · 아이들러 3 g 고정."""
import sys, json, numpy as np
from scipy import ndimage
from concurrent.futures import ProcessPoolExecutor
import model as M, support as S
RHO = 1.24e-3; H = S.H
COSMETIC = ("head_shell", "face", "face_back", "ear", "back_panel", "hatch")
FIXED = dict(servo=65.2)


def printed(mesh, name):
    V = S.voxel(mesh); lo = mesh.bounds[0]
    wall, inf = (0.8, 0.10) if name in COSMETIC else (1.2, 0.20)
    if name.startswith("foot"): W = V * RHO * H ** 3
    else:
        D = ndimage.distance_transform_edt(np.pad(V, 1))[1:-1, 1:-1, 1:-1] * H
        sh = V & (D <= wall + 0.4 + H / 2); W = (sh + (V & ~sh) * inf) * RHO * H ** 3
    i = np.nonzero(W); w = W[i]; P = np.stack(i, 1) * H + lo + np.array([-H / 2, -H / 2, H / 2])
    return w, P


def fixed(mesh, g):
    mesh = mesh.copy(); m, c, I = mesh.mass_properties.mass, mesh.center_mass, mesh.moment_inertia
    return g, c, I * (g / m)


def props(w, P):
    m = w.sum(); c = (P * w[:, None]).sum(0) / m; d = P - c; r2 = (d ** 2).sum(1)
    I = np.eye(3) * (w * r2).sum() - (d * w[:, None]).T @ d + np.eye(3) * m * H * H / 6
    return m, c, I


def one(it):
    ln, n, kind, mesh, _, g = it
    if kind == "print": m, c, I = props(*printed(mesh, n))
    else: m, c, I = fixed(mesh, {"servo": 65.2}.get(kind, (4.0 if n.startswith("horn") else 3.0) if kind == "horn" else g))
    return ln, n, kind, float(m), c, I


def all_links():
    with ProcessPoolExecutor(24) as ex: R = list(ex.map(one, M.load()["items"]))
    out = {}
    for ln in M.LINKS:
        rs = [r for r in R if r[0] == ln]; m = sum(r[3] for r in rs); c = sum(r[3] * r[4] for r in rs) / m
        I = sum(r[5] + r[3] * ((r[4] - c) @ (r[4] - c) * np.eye(3) - np.outer(r[4] - c, r[4] - c)) for r in rs)
        out[ln] = dict(mass_g=m, com_world=c.tolist(), inertia_gmm2=I.tolist(), parts={f"{r[1]}": round(r[3], 1) for r in rs})
    return out


if __name__ == "__main__":
    L = all_links(); tot = sum(v["mass_g"] for v in L.values()); com = sum(np.array(v["com_world"]) * v["mass_g"] for v in L.values()) / tot
    print("합계", round(tot, 1), "g  무게중심", com.round(1)); [print(f"  {k:16s} {v['mass_g']:7.1f} {np.round(v['com_world'],1)} {v['parts']}") for k, v in L.items()]
    json.dump(dict(links=L, total_g=tot, com=com.tolist()), open("../sim/model/mass_kitoru_v24_light.json", "w"), indent=1, ensure_ascii=False)
