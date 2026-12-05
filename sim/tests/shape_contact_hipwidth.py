"""고관절 반폭을 좁히면(발 자리 그대로) 형상 처음 닿는 각이 어떻게 바뀌나 — 형상 고치기 전에 반폭을 고르는 검사.

지금 형상(build21_arm 부품 솔리드, 반폭 40)을 그대로 쓰고, 다리 하나(고관절 요 링크 ~ 발)의 솔리드와 관절 점을
가운데 쪽으로 Δ = 40 − 반폭 만큼 옮긴 뒤, 발판(바닥 판 · 패드 · 테두리)만 바깥으로 Δ 되돌린다(발 자리 그대로 =
FOOT_OUT_MM 10 → 10 + Δ). 발목 롤 혼 기둥 · 받침 블록 · 기둥 보스(다리 중심 ±17.5 안, 판 아래로 안 내려감)는 다리를
따라간다(build20.widen_ranges 의 keep 과 같은 생각). 몸통(요 서보 포함)은 그대로라 몸통 쪽 형상 맞춤은 여기서 안 본다.

닿음 판정은 shape_contact_v22.py 와 같다(격자점 1 mm, 양쪽 방향, 영점에서 겹친 쌍 뺌, 0.5° 걸음 + 이분 4번).
반폭 40 은 walk/ranges/results/v22/single.json 을 되풀이해야 한다(옮기는 방법 확인).

Run:  cd code_v17 && HIP_HALF_MM=40 ../sim/.venv/bin/python ../sim/tests/shape_contact_hipwidth.py      (모델 1.5 분 + 훑기)
      새 형상(반폭 36 빌드, 옮기지 않음): HALVES=36 SC_OUT=shape_contact_v23.json ../sim/.venv/bin/python ../sim/tests/shape_contact_hipwidth.py
Out:  stdout + sim/model/shape_contact_hipwidth.json (SC_OUT)
"""
import os, sys, json, copy
import numpy as np
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
CODE = os.path.join(HERE, "..", "..", "code_v17")
sys.path.insert(0, CODE)
os.chdir(CODE)
import geom4, build4
from geom4 import rot, apply
import build21_arm as BM
import build20 as B20

STEP = 1.0
HALVES = [float(x) for x in os.environ.get("HALVES", "40,36,35,34,33").split(",")]
LEGP = ("hip_yaw_link", "hip_roll_link", "thigh", "shank", "ankle_link", "foot")
NEED = ["torso", "R_arm", "R_forearm"] + [f"{s}_{k}" for s in "RL" for k in LEGP]
L0, J0, _ = BM.build_model()


BUILD_HALF = B20.HIP_HALF_MM      # 빌드한 반폭(build20 HIP_HALF_MM, 환경 변수로 고름). 훑기는 여기서 h 로 옮긴다


def sole_moves(s, sg):
    """발판 쪽 솔리드인가(바닥 판 · 패드 · 테두리): 판 아래까지 내려가거나 다리 중심 ±17.5 밖으로 나간다"""
    (x0, x1), (y0, y1), (z0, z1) = build4.aabb(build4.sampled(s))
    ylo, yhi = sorted((sg * y0, sg * y1))          # |y| 쪽으로 바꿈(L 은 그대로, R 은 뒤집음)
    return z0 < -69.0 or ylo < BUILD_HALF - 18.0 or yhi > BUILD_HALF + 18.0


def shifted(h):
    d = BUILD_HALF - h
    L = copy.deepcopy({k: L0[k] for k in NEED}); J = copy.deepcopy(J0)
    n_sole = 0
    for s, sg in (("R", -1), ("L", 1)):
        v_in = (0.0, -sg * d, 0.0)                  # 가운데 쪽
        for k in LEGP:
            for pn, ss in L[f"{s}_{k}"]["parts"].items():
                out = []
                for x in ss:
                    if k == "foot" and pn.endswith("foot_sole") and sole_moves(x, sg):
                        n_sole += 1; out.append(x)              # 안쪽 Δ + 바깥 Δ = 그대로
                    else:
                        out.append(build4.to_local(x, tuple(-c for c in v_in)))
                L[f"{s}_{k}"]["parts"][pn] = out
        for j in J:
            if j["name"].startswith(s + "_") and j["child"].startswith(s + "_") and j["child"][2:] in LEGP:
                p = list(j["point_mm"]); p[1] = p[1] + v_in[1]; j["point_mm"] = tuple(p)
    return L, J, n_sole


class Model:
    def __init__(self, h):
        self.h = h
        self.L, self.J, self.n_sole = shifted(h)
        self.JD = {j["name"]: j for j in self.J}
        self.CHILD = {j["child"]: j for j in self.J}
        self.SOL = {ln: [(pn, s) for pn, ss in self.L[ln]["parts"].items() if "joint_disc" not in pn for s in ss
                         if not (s[0] == "cyl" and s[2] == build4.DISC)] for ln in self.L}
        self.BB = {id(s): build4.aabb(build4.sampled(s)) for ss in self.SOL.values() for _, s in ss}
        self.PTS = {ln: [(pn, geom4.samples(s, STEP)) for pn, s in self.SOL[ln]] for ln in self.L}

    def path(self, ln):
        p = []
        while ln in self.CHILD:
            j = self.CHILD[ln]; p.append(j["name"]); ln = j["parent"]
        return p[::-1]

    def pose(self, ln, q):
        M = np.eye(4)
        for jn in self.path(ln):
            M = M @ rot(self.JD[jn]["axis"], q.get(jn, 0.0), self.JD[jn]["point_mm"])
        return M

    def hits(self, a, Ma, b, Mb, base=()):
        out = []
        Mi = np.linalg.inv(Mb) @ Ma
        for pn, P in self.PTS[a]:
            if not len(P):
                continue
            Q = apply(Mi, P); qlo, qhi = Q.min(0), Q.max(0)
            for fn, f in self.SOL[b]:
                bb = self.BB[id(f)]
                if any(qhi[i] < bb[i][0] or qlo[i] > bb[i][1] for i in range(3)) or (a, pn, b, fn) in base:
                    continue
                sel = np.all((Q >= [x[0] for x in bb]) & (Q <= [x[1] for x in bb]), axis=1)
                if sel.any():
                    n = int(geom4.inside(f, Q[sel], 0.05).sum())
                    if n:
                        out.append((a, pn, b, fn, n))
        return out

    def collide(self, q, A, B, base=()):
        res = []
        for a in A:
            for b in B:
                Ma, Mb = self.pose(a, q), self.pose(b, q)
                res += self.hits(a, Ma, b, Mb, base) + self.hits(b, Mb, a, Ma, base)
        return res

    def gap_zero(self, A, B):
        """영점 자세에서 A 솔리드 격자점과 B 솔리드 격자점 사이 가장 짧은 거리(격자 1 mm 라 약 ±1 mm)"""
        from scipy.spatial import cKDTree
        P = np.vstack([P for a in A for _, P in self.PTS[a] if len(P)])
        Q = np.vstack([Q for b in B for _, Q in self.PTS[b] if len(Q)])
        d, i = cKDTree(Q).query(P)
        k = int(np.argmin(d))
        return float(d[k]), [round(float(c), 1) for c in P[k]], [round(float(c), 1) for c in Q[i[k]]]


MODELS = {}


def sweep(args):
    h, name, q0, jn_dirs, A, B = args
    M = MODELS[h]
    base = {(x[0], x[1], x[2], x[3]) for x in M.collide(q0, A, B)}
    lo, a = 0.0, 0.5

    def q_at(t):
        q = dict(q0)
        for jn, sg in jn_dirs:
            q[jn] = q.get(jn, 0.0) + sg * t
        return q
    while a <= 180:
        if M.collide(q_at(a), A, B, base):
            hi = a
            for _ in range(4):
                mid = 0.5 * (lo + hi)
                if M.collide(q_at(mid), A, B, base):
                    hi = mid
                else:
                    lo = mid
            hh = max(M.collide(q_at(hi), A, B, base), key=lambda x: x[4])
            return dict(half=h, sweep=name, free=round(lo, 2), first_hit=round(hi, 2), pair=f"{hh[0]}:{hh[1]} <-> {hh[2]}:{hh[3]}",
                        baseline=len(base))
        lo = a; a += 0.5
    return dict(half=h, sweep=name, free=None, first_hit=None, pair=None, baseline=len(base))


def gap_one(h):
    M = MODELS[h]
    leg = lambda s: [f"{s}_{k}" for k in ("hip_roll_link", "thigh", "shank", "ankle_link", "foot")]
    return h, M.gap_zero(leg("R"), leg("L")), M.n_sole


LEGR = ["R_hip_roll_link", "R_thigh", "R_shank", "R_ankle_link", "R_foot"]
LEGL = ["L_hip_roll_link", "L_thigh", "L_shank", "L_ankle_link", "L_foot"]


def tasks(h):
    T = [(h, "R_hip_yaw -", {}, [("R_hip_yaw", -1)], LEGR, LEGL),
         (h, "R_hip_yaw +", {}, [("R_hip_yaw", 1)], LEGR, LEGL),
         (h, "R_hip_roll + (inward, L at 0)", {}, [("R_hip_roll", 1)], LEGR, LEGL),
         (h, "both hip_roll inward", {}, [("R_hip_roll", 1), ("L_hip_roll", -1)], LEGR, LEGL),
         (h, "R_hip_roll - (out, arms 0)", {}, [("R_hip_roll", -1)], ["R_arm", "R_forearm", "torso"], LEGR),
         (h, "R_hip_pitch -", {}, [("R_hip_pitch", -1)], ["torso"], LEGR[1:]),
         (h, "R_hip_pitch +", {}, [("R_hip_pitch", 1)], ["torso"], LEGR[1:]),
         (h, "R_ankle_roll -", {}, [("R_ankle_roll", -1)], ["R_shank", "R_ankle_link"], ["R_foot"]),
         (h, "R_ankle_roll +", {}, [("R_ankle_roll", 1)], ["R_shank", "R_ankle_link"], ["R_foot"]),
         (h, "R_ankle_pitch -", {}, [("R_ankle_pitch", -1)], ["R_shank"], ["R_foot"]),
         (h, "R_ankle_pitch +", {}, [("R_ankle_pitch", 1)], ["R_shank"], ["R_foot"]),
         (h, "both hip_yaw inward-back", {}, [("R_hip_yaw", -1), ("L_hip_yaw", 1)], LEGR, LEGL),
         (h, "R_knee + (hip pitch 0)", {}, [("R_knee", 1)], ["torso", "R_hip_roll_link", "R_thigh"], ["R_shank", "R_ankle_link", "R_foot"])]
    for rr in (20, -20):
        for sg in (-1, 1):
            T.append((h, f"R_ankle_pitch {'+' if sg > 0 else '-'} roll {rr}", {"R_ankle_roll": rr}, [("R_ankle_pitch", sg)], ["R_shank"], ["R_foot"]))
    # 고관절 요 끝에서 안쪽 롤(걷기 중 돌기 + 옆 무게 옮기기): 요 ±15 를 잡고 R 롤 안쪽
    for yw in (-15, 15):
        T.append((h, f"R_hip_roll + at R_hip_yaw {yw}", {"R_hip_yaw": yw}, [("R_hip_roll", 1)], LEGR, LEGL))
    return T


if __name__ == "__main__":
    for h in HALVES:
        MODELS[h] = Model(h)
    allt = [t for h in HALVES for t in tasks(h)]
    with Pool(min(70, len(allt))) as p:
        res = p.map(sweep, allt)
        gaps = p.map(gap_one, HALVES)
    for r in res:
        print(f"h{r['half']:.0f} {r['sweep']:36s} first hit {r['first_hit']}  {r['pair']}  (baseline {r['baseline']})")
    for h, g, n in gaps:
        print(f"h{h:.0f} zero-pose leg gap (shape grid points, +-1 mm) {g[0]:.1f} mm at R {g[1]} / L {g[2]}  sole solids moved back out {n}")
    # merged with an earlier run of other HALVES (same file)
    dst = os.path.join(HERE, "..", "model", os.environ.get("SC_OUT", "shape_contact_hipwidth.json"))
    old = json.load(open(dst)) if os.path.exists(dst) else dict(sweeps=[], gap_zero=[])
    gz = [dict(half=h, gap_mm=g[0], at_R=g[1], at_L=g[2], sole_solids=n) for h, g, n in gaps]
    json.dump(dict(step_mm=STEP, build="build21_arm", build_half=BUILD_HALF, method="leg shifted inward by 40 - half, foot sole solids back out",
                   sweeps=[r for r in old["sweeps"] if r["half"] not in HALVES] + res,
                   gap_zero=[r for r in old["gap_zero"] if r["half"] not in HALVES] + gz), open(dst, "w"), indent=1)
