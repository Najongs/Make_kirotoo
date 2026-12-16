"""v24 전체 검사: ① 0 자세 겹침 부피 ② 관절마다 처음 닿는 각(모든 링크 짝) ③ 자주 쓰는 겹친 자세 ④ 드라이버 길."""
import sys, json, itertools, numpy as np, trimesh, fcl
from concurrent.futures import ProcessPoolExecutor
import model as M
R = M.load(); ITEMS = R["items"]
BY = {ln: [i for i in ITEMS if i[0] == ln] for ln in M.LINKS}


def bvh(m):
    b = fcl.BVHModel(); b.beginModel(len(m.vertices), len(m.faces)); b.addSubModel(m.vertices, m.faces); b.endModel(); return b
BV = {ln: [(i[1], bvh(i[3])) for i in BY[ln]] for ln in M.LINKS}
REQ, RES = fcl.CollisionRequest(), fcl.CollisionResult


def tf(T): return fcl.Transform(T[:3, :3], T[:3, 3])


def hit(a, b, q, skip=()):
    """링크 a, b 사이에 닿는 부품 짝."""
    Ta, Tb = tf(M.pose(a, q)), tf(M.pose(b, q)); out = []
    for na, ga in BV[a]:
        oa = fcl.CollisionObject(ga, Ta)
        for nb, gb in BV[b]:
            if (na, nb) in skip or (nb, na) in skip: continue
            if fcl.collide(oa, fcl.CollisionObject(gb, Tb), REQ, RES()): out.append((na, nb))
    return out


def overlap0():
    """모든 부품 짝의 0 자세 겹침 부피(mm3)."""
    out = []
    for a, b in itertools.combinations(ITEMS, 2):
        la, ha = a[3].bounds; lb, hb = b[3].bounds
        if (la > hb - .01).any() or (lb > ha - .01).any(): continue
        if a[2] != "print" and b[2] != "print": continue
        try: v = trimesh.boolean.intersection([a[3], b[3]], engine="manifold").volume
        except Exception as e: v = float("nan")
        if not v < 0.5: out.append((a[0], a[1], b[0], b[1], round(float(v), 1)))
    return out


SK = {}
def same_servo(a, b):
    return {(x, y) for x, _ in BV[a] for y, _ in BV[b] if x.split("_", 1)[-1] == y.split("_", 1)[-1] and {x.split("_")[0], y.split("_")[0]} & {"servo"}}


def down(j):
    """관절 j 아래 링크들."""
    return [l for l in M.LINKS if j in M.path(l)]


def first(task):
    """j 를 부호 방향으로 1° 씩, 닿으면 0.05° 까지 좁힘."""
    name, j, sg, hold, pairs, cap = task
    skip = set()
    for a, b in pairs: skip |= same_servo(a, b)
    base = [p for a, b in pairs for p in hit(a, b, {**hold, j: 0.0}, skip)]
    skip |= set(base)
    f = lambda d: next((h for a, b in pairs for h in hit(a, b, {**hold, j: sg * d}, skip)), None)
    lo, d, h = 0.0, 1.0, None
    while d <= cap:
        h = f(d)
        if h: break
        lo = d; d += 1.0
    if not h: return dict(name=name, joint=j, dir=sg, free=sg * cap, hit=None, base=base)
    hi = d
    while hi - lo > 0.05:
        m = (lo + hi) / 2; g = f(m)
        if g: hi, h = m, g
        else: lo = m
    return dict(name=name, joint=j, dir=sg, free=round(sg * lo, 2), hit=h, base=base)


def tasks():
    T = []
    allp = list(itertools.combinations(M.LINKS, 2))
    def add(name, j, sg, hold={}, only=None, cap=179):
        dn = set(down(j)); pr = [(a, b) for a, b in allp if (a in dn) != (b in dn)]
        if only: pr = [p for p in pr if only(*p)]
        T.append((name, j, sg, hold, pr, cap))
    opp = lambda a, b: not ({a[:2], b[:2]} == {"R_", "L_"})
    for j in [k for k in M.JOINTS if not k.startswith("L_")]:
        for sg in (-1, 1): add("혼자", j, sg)
    noarm = lambda a, b: "arm" not in a + b
    add("롤 바깥, 팔 빼고", "R_hip_roll", -1, {}, noarm)
    add("피치, 팔 빼고 −", "R_hip_pitch", -1, {}, noarm); add("피치, 팔 빼고 +", "R_hip_pitch", 1, {}, noarm)
    for hp in (-110, -60, 60): add(f"무릎, 고관절 {hp}", "R_knee", 1, {"R_hip_pitch": hp}, noarm)
    for rr in (-20, 20):
        for sg in (-1, 1): add(f"발목 피치, 롤 {rr}", "R_ankle_pitch", sg, {"R_ankle_roll": rr})
    for el in (-90, 90):
        for sg in (-1, 1): add(f"어깨, 팔꿈치 {el}", "R_arm_swing", sg, {"R_elbow": el})
    for sh in (-60, 60):
        for sg in (-1, 1): add(f"팔꿈치, 어깨 {sh}", "R_elbow", sg, {"R_arm_swing": sh})
    return T


def both(j, sgR, sgL, cap=60):
    """두 다리를 거울로 같이 돌릴 때."""
    L = "L" + j[1:]; pr = [(a, b) for a in M.LINKS if a.startswith("R_") for b in M.LINKS if b.startswith("L_")]
    for d in np.arange(0, cap, 0.1):
        h = next((h for a, b in pr for h in hit(a, b, {j: sgR * d, L: sgL * d})), None)
        if h: return dict(name="둘 같이", joint=j, dir=sgR, free=round(sgR * (d - .1), 2), hit=h)
    return dict(name="둘 같이", joint=j, dir=sgR, free=sgR * cap, hit=None)


def ray_screws():
    """드라이버(Ø6 × 60)가 머리 쪽에서 곧게 들어오는 길: 그 나사를 조일 때 이미 있는 물건과 겹치는지는 order.py 가 순서대로 본다."""


if __name__ == "__main__":
    o = overlap0(); print("0 자세 겹침 짝", len(o))
    for x in sorted(o, key=lambda x: -x[-1])[:40]: print("  ", x)
    T = tasks()
    with ProcessPoolExecutor(40) as ex:
        RR = list(ex.map(first, T)); BB = list(ex.map(both, ["R_hip_yaw", "R_hip_roll"], [-1, 1], [1, -1]))
    for r in RR + BB: print(f"{r['name']:18s} {r['joint']:14s} {'+' if r['dir']>0 else '-'} {r['free']:8.2f}  {r['hit']}  {'시작부터 닿음 '+str(r['base'][:3]) if r.get('base') else ''}")
    json.dump(dict(overlap=o, sweep=RR + BB), open(sys.argv[1] if len(sys.argv) > 1 else "../out24/check_v24.json", "w"), ensure_ascii=False, indent=1, default=str)
