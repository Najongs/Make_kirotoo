"""조립 걸음마다 그림 한 장(새로 넣는 것만 색, 앞서 놓인 것은 회색, 나사는 빨강) → /raid/kiro-ai/kiro_v24/steps/NN.png + steps.json.
오른쪽 다리 · 팔만 그린다(왼쪽은 같음). order.py 의 순서 · 나사를 그대로 쓴다."""
import os, json, sys, numpy as np, trimesh
from concurrent.futures import ProcessPoolExecutor
import model as M, order as O, render as RD
OUT = "/raid/kiro-ai/kiro_v24/steps"; os.makedirs(OUT, exist_ok=True)
RED, GREY = (.86, .15, .12), (.80, .81, .83)
VIEW = {}                                  # 걸음 이름 앞부분 -> (az, el)
VIEW.update({"오른다리 1": (60, -20), "오른다리 2": (60, 12), "오른다리 3": (60, 15), "오른다리 4": (60, -15), "오른다리 5": (60, 15), "오른다리 6": (60, -10), "오른다리 7": (60, 15), "오른다리 8": (60, -10),
             "몸통 1": (150, -35), "몸통 2R": (60, 12), "몸통 3R": (60, 15), "몸통 4": (150, -40), "몸통 5": (150, 35), "몸통 6": (150, -35), "몸통 7": (150, -35), "몸통 8": (150, -25), "몸통 9": (150, 25),
             "몸통 10": (150, -25), "오른팔 1": (60, 15), "오른팔 2": (60, 10), "오른팔 3": (60, -15), "몸통 11": (30, -20), "머리 1": (150, -15), "머리 2": (30, -15), "머리 3": (150, -10), "마지막 1": (150, -12), "마지막 2": (60, -8)})
SPECIAL = {"몸통 9": {"torso/deck": (0, 0, 0), "servo_R_arm": (0, 0, 70), "servo_L_arm": (0, 0, 70), "horn_R_arm": (0, 0, 70), "horn_L_arm": (0, 0, 70), "idler_R_arm": (0, 0, 70), "idler_L_arm": (0, 0, 70), "head_nod": (0, 0, 95), "switch": (0, 0, 55), "dc_jack": (0, 0, 55)},
           "머리 1": {"head/ear": (0, 45, 0), "head/ear#2": (0, -45, 0)}}


def bolt(p, d, kind, off):
    L, r = (8, 1.35) if kind == "M2.5x8" else (5, 1.1); p = p - d * off
    return [trimesh.creation.cylinder(radius=r, segment=[p, p + d * L], sections=16), trimesh.creation.cylinder(radius=2.5 if L == 8 else 2.1, segment=[p - d * 2, p], sections=20)]


def draw(a):
    i, (name, base, add, d, sc, q) = a; key = next((k for k in sorted(VIEW, key=len, reverse=True) if name.startswith(k)), None)
    az, el = VIEW.get(key, (60, -15)); sp = next((v for k, v in SPECIAL.items() if name.startswith(k)), None); D = np.zeros(3) if d is None else np.array(d, float) * (30 if any(x.startswith("+") for x in add) else 42)
    def off(k):
        if sp is None: return D
        return np.array(next((v for s, v in sp.items() if k == s), next((v for s, v in sp.items() if s in k and "/" not in s), (0, 0, 0))), float)
    its, foc = [], []
    for k in base: its.append((O.mesh(k, q), GREY if O.IT[k][2] != "servo" else (.62, .63, .66)))
    for k in add:
        m = O.mesh(k, q).copy(); m.apply_translation(off(k)); its.append((m, O.IT[k][4])); foc.append(m.bounds)
    n = {}
    for key2, want in sc:
        for kind, p, dd, mate in O.scr(key2, want):
            if q: R = M.pose(O.IT[key2][0], q); p = trimesh.transform_points([p], R)[0]; dd = R[:3, :3] @ dd
            o = off(key2) if key2 in add else np.zeros(3)
            for b in bolt(p + o, dd, kind, 13): its.append((b, RED)); foc.append(b.bounds)
            lab = ("servo" if mate.startswith("servo") else "horn" if mate.startswith("horn") else "part"); n[f"{kind}|{lab}"] = n.get(f"{kind}|{lab}", 0) + 1
    foc = np.array(foc); lo, hi = foc[:, 0].min(0), foc[:, 1].max(0)
    if len(base) and len(base) < 26: A = np.array([x[0].bounds for x in its]); lo, hi = A[:, 0].min(0), A[:, 1].max(0)
    img = RD.shot(its, az=az, el=el, size=(1040, 800), look=(lo + hi) / 2, extent=np.linalg.norm(hi - lo) / 2 * 1.02)
    from PIL import Image
    im = Image.fromarray(img); bb = np.argwhere(np.asarray(im.convert("L")) < 250)
    if len(bb): y0, x0 = bb.min(0); y1, x1 = bb.max(0); im = im.crop((max(0, x0 - 8), max(0, y0 - 8), min(1040, x1 + 8), min(800, y1 + 8)))
    im.save(f"{OUT}/{i:02d}.png"); return dict(i=i, name=name, screws=n)


if __name__ == "__main__":
    st, _ = O.build(); st = [s for s in st if not (s[0].startswith(("왼", "몸통 2L", "몸통 3L")) or "왼다리" in s[0])]
    with ProcessPoolExecutor(8) as ex: R = list(ex.map(draw, enumerate(st)))
    json.dump(R, open(f"{OUT}/steps.json", "w"), ensure_ascii=False, indent=1)
    from PIL import Image, ImageDraw
    W = Image.new("RGB", (6 * 330, (len(R) + 5) // 6 * 270), "white")
    for k, r in enumerate(R):
        im = Image.open(f"{OUT}/{r['i']:02d}.png"); im.thumbnail((320, 250)); W.paste(im, (k % 6 * 330, k // 6 * 270 + 15)); ImageDraw.Draw(W).text((k % 6 * 330 + 4, k // 6 * 270), str(r["i"]), fill="black")
        print(r)
    W.save(f"{OUT}/sheet.png")
