"""v24 다리 · 팔 부품 검사: ① 부피 · 대칭 ② 서포트(support.py, 출력 방향) ③ 0 자세 겹침
④ 관절마다 이웃 링크가 처음 닿는 각과 닿는 짝 ⑤ 포크를 홈 방향으로 밀어 넣는 길 ⑥ 나사 드라이버 길(그 부품 · 같은 링크만).
오른다리 로컬 · 왼팔 세계 좌표. 서보 몸 · 혼 · 아이들러는 lib.ServoFrame, M2.5 머리는 SCREWS 에서 Ø5 × 2.
사용: python check_legs_arms.py [support|zero|range|slide|driver|sym]... (없으면 전부)"""
import os, sys, math, tempfile, json
import numpy as np, trimesh, manifold3d as mf
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import legs as L, arms as A
from lib import cyl
TMP = "/raid/kiro-ai/kiro_v24/legs_tmp"; os.makedirs(TMP, exist_ok=True)
THR = float(os.environ.get("THR", 0.5))   # mm3 — 이보다 큰 겹침을 「닿음」으로 셈(혼 면은 닿기만 하도록 설계)


def to_mesh(solid, tol=0.03, ang=0.2):
    from build123d import export_stl
    fd, p = tempfile.mkstemp(suffix=".stl", dir=TMP); os.close(fd)
    export_stl(solid, p, tolerance=tol, angular_tolerance=ang)
    m = trimesh.load(p, force="mesh"); os.unlink(p); m.merge_vertices()
    return m


def to_mf(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def heads(screws, M=np.eye(4)):
    """M2.5 냄비머리 Ø5 × 2 (판 바깥으로 나옴). M2 머리는 카운터보어 안이라 뺌."""
    out = []
    for k, p, d, _ in screws:
        if k != "M2.5x8":
            continue
        out.append(cyl(p, tuple(-c for c in d), 2.5, 2.0))
    return out


def T(z=0.0, y=0.0):
    return trimesh.transformations.translation_matrix((0, y, z))


# ------------------------------------------------------------------ 모델(오른다리 로컬 · 왼팔)
def build():
    P = {n: fn() for n, fn in {**L.PARTS, **A.PARTS}.items()}
    S = {**L.SCREWS, **A.SCREWS}
    item = {}

    def add(link, name, solid, M=np.eye(4)):
        m = to_mesh(solid); m.apply_transform(M); item[name] = (link, m)

    add("yaw", "leg_yaw", P["leg_yaw"])
    add("roll", "leg_roll", P["leg_roll"])
    add("thigh", "thigh", P["leg_link"], T(L.Z_KNEE))
    add("shank", "shank", P["leg_link"], T(L.Z_ANK))
    add("ankle", "leg_ankle", P["leg_ankle"])
    add("foot", "foot_R", P["foot_R"])
    add("upper", "arm_upper", P["arm_upper"])
    add("fore", "arm_fore", P["arm_fore"])
    SV = {"roll": (L.S_ROLL, "yaw", "roll"), "pitch": (L.S_PITCH, "roll", "thigh"),
          "knee": (L.ServoFrame((0, 0, L.Z_KNEE), "-y", "z"), "thigh", "shank"), "apitch": (L.S_APITCH, "shank", "ankle"),
          "aroll": (L.S_AROLL, "ankle", "foot"), "elbow": (A.EL, "upper", "fore")}
    for n, (F, b, h) in SV.items():
        add(b, f"servo_{n}", F.body()); add(h, f"horn_{n}", F.horn()); add(h, f"idler_{n}", F.idler())
    add("yaw", "horn_yaw", L.S_YAW.horn())
    for link, part, M in (("yaw", "leg_yaw", np.eye(4)), ("roll", "leg_roll", np.eye(4)), ("thigh", "leg_link", T(L.Z_KNEE)),
                          ("shank", "leg_link", T(L.Z_ANK)), ("ankle", "leg_ankle", np.eye(4)), ("upper", "arm_upper", np.eye(4))):
        for i, h in enumerate(heads(S[part])):
            add(link, f"head_{link}_{i}", h, M)
    return item


JOINTS = {   # 이름: (부모 링크, 자식 링크들, 축, 점, 요구 (−, +) 도 — 부호는 축 + 오른손)
    "hip_roll": (["yaw"], ["roll"], "x", (0, 0, L.Z_ROLL), (34, 34)),
    "hip_pitch": (["roll"], ["thigh"], "y", (0, 0, L.Z_PITCH), (118, 115)),
    "knee": (["thigh"], ["shank"], "y", (0, 0, L.Z_KNEE), (0, 118)),
    "ankle_pitch": (["shank"], ["ankle", "foot"], "y", (0, 0, L.Z_ANK), (83.2, 29.6)),
    "ankle_roll": (["ankle"], ["foot"], "x", (0, 0, L.Z_ANK), (28, 28)),
    "elbow": (["upper"], ["fore"], "y", (0, A.YC, A.Z_EL), (135, 135)),
}
AX = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}
SKIP = {("servo_roll", "horn_roll"), ("servo_roll", "idler_roll"), ("servo_pitch", "horn_pitch"), ("servo_pitch", "idler_pitch"),
        ("servo_knee", "horn_knee"), ("servo_knee", "idler_knee"), ("servo_apitch", "horn_apitch"), ("servo_apitch", "idler_apitch"),
        ("servo_aroll", "horn_aroll"), ("servo_aroll", "idler_aroll"), ("servo_elbow", "horn_elbow"), ("servo_elbow", "idler_elbow")}


def load():
    import pickle
    f = os.path.join(TMP, "items.pkl")
    src = b"".join(open(os.path.join(HERE, n), "rb").read() for n in ("lib.py", "legs.py", "arms.py", "check_legs_arms.py"))
    import hashlib
    key = hashlib.sha1(src).hexdigest()
    if os.path.exists(f):
        k, it = pickle.load(open(f, "rb"))
        if k == key:
            return it
    it = build()
    pickle.dump((key, it), open(f, "wb"))
    return it


def ivol(a, b):
    return (a ^ b).volume()


def _bb_hit(a, b, pad=0.0):
    (a0, a1), (b0, b1) = a, b
    return np.all(a0 - pad <= b1) and np.all(b0 - pad <= a1)


def _bbox(m):
    b = m.bounding_box(); return np.array(b[:3]), np.array(b[3:])


def contacts(par, chi, Mc):
    """부모 · 자식(변환 Mc) 짝마다 겹침 부피."""
    out = []
    for na, a in par:
        ba = _bbox(a)
        for nb, b in chi:
            if (na, nb) in SKIP or (nb, na) in SKIP:
                continue
            bt = b.transform(Mc[:3, :].tolist())
            if not _bb_hit(ba, _bbox(bt)):
                continue
            v = ivol(a, bt)
            if v > THR:
                out.append((na, nb, round(v, 2)))
    return out


def _sweep(args):
    jn, sgn = args
    it = load(); par_l, chi_l, ax, p, _ = JOINTS[jn]
    par = [(n, to_mf(m)) for n, (l, m) in it.items() if l in par_l]
    chi = [(n, to_mf(m)) for n, (l, m) in it.items() if l in chi_l]
    R = lambda a: trimesh.transformations.rotation_matrix(math.radians(a), AX[ax], p)
    prev = 0.0
    a = 1.0
    while a <= 180.0:
        c = contacts(par, chi, R(sgn * a))
        if c:
            lo, hi = prev, a
            while hi - lo > 0.1:
                mid = (lo + hi) / 2
                if contacts(par, chi, R(sgn * mid)):
                    hi = mid
                else:
                    lo = mid
            c = contacts(par, chi, R(sgn * (hi + 0.5)))
            return jn, sgn, round(lo, 1), c
        prev = a; a += 1.0
    return jn, sgn, None, []


def run_range():
    only = os.environ.get("JOINTS")
    jobs = [(j, s) for j in JOINTS for s in (-1, 1) if not only or j in only.split(",")]
    with ProcessPoolExecutor(len(jobs)) as ex:
        R = list(ex.map(_sweep, jobs))
    out = {}
    for jn, s, ang, c in R:
        req = JOINTS[jn][4][0 if s < 0 else 1]
        ok = "통과" if (ang is None or ang >= req) else "모자람"
        a = "180 넘음" if ang is None else f"{s * ang:+.1f}°"
        print(f"{jn:12s} {'−' if s < 0 else '+'} 처음 닿는 각 {a:>9s} (요구 {s * req:+.1f}) {ok}  {c[:3]}")
        out[f"{jn}{'-' if s < 0 else '+'}"] = dict(angle=None if ang is None else s * ang, req=s * req, pairs=c[:4])
    json.dump(out, open(os.path.join(TMP, "range.json"), "w"), ensure_ascii=False, indent=1)


def run_zero():
    it = load(); M = {n: to_mf(m) for n, (l, m) in it.items()}
    names = list(M); bad = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if (a, b) in SKIP or (b, a) in SKIP:
                continue
            if not _bb_hit(_bbox(M[a]), _bbox(M[b])):
                continue
            v = ivol(M[a], M[b])
            if v > 0.05:
                bad.append((a, b, round(v, 2)))
    print("0 자세 겹침(> 0.05 mm3):", bad if bad else "없음")


SLIDES = {   # 포크 부품(같이 움직이는 것), 고정된 것, 미는 방향 u (부품은 −u·d 에서 0 으로 들어옴)
    "leg_roll": (["leg_roll", "servo_pitch"], ["leg_yaw", "servo_roll", "horn_roll", "idler_roll", "horn_yaw"], (0, 0, 1)),
    "thigh": (["thigh", "servo_knee"], ["leg_roll", "servo_pitch", "horn_pitch", "idler_pitch"], (0, 0, 1)),
    "shank": (["shank", "servo_apitch"], ["thigh", "servo_knee", "horn_knee", "idler_knee"], (0, 0, 1)),
    "leg_ankle": (["leg_ankle", "servo_aroll"], ["shank", "servo_apitch", "horn_apitch", "idler_apitch"], (1, 0, 0)),
    "foot_R": (["foot_R"], ["leg_ankle", "servo_aroll", "horn_aroll", "idler_aroll"], (0, 0, 1)),
    "arm_fore": (["arm_fore"], ["arm_upper", "servo_elbow", "horn_elbow", "idler_elbow"], (0, 0, 1)),
}


def run_slide():
    it = load(); M = {n: to_mf(m) for n, (l, m) in it.items()}
    for k, (mov, fix, u) in SLIDES.items():
        fix += [n for n in M if n.startswith("head_") and it[n][0] == it[fix[0]][0]]
        worst = []
        for d in range(0, 42, 2):
            Mt = T().copy(); Mt[:3, 3] = -np.array(u, float) * d
            c = contacts([(n, M[n]) for n in fix], [(n, M[n]) for n in mov], Mt)
            if c:
                worst.append((d, c[:2]))
        print(f"밀어 넣기 {k:9s} u {u}: {'겹침 없음' if not worst else worst[:4]}")


def run_driver():
    """머리 쪽 Ø6 × 60 원기둥(머리 윗면부터)이 그 부품과 같은 링크 부품에 닿는지.
    M2 혼 나사는 Ø4.8 카운터보어 안에 머리가 있어 Ø6 은 늘 벽에 닿는다 — M2 는 Ø4 대(#0 드라이버)로 본다."""
    it = load(); P = {**L.SCREWS, **A.SCREWS}
    where = {"leg_yaw": ("leg_yaw", np.eye(4), []), "leg_roll": ("leg_roll", np.eye(4), []), "leg_link": ("thigh", T(L.Z_KNEE), []),
             "leg_ankle": ("leg_ankle", np.eye(4), ["shank", "servo_apitch"]), "foot_R": ("foot_R", np.eye(4), ["leg_ankle", "servo_aroll"]),
             "arm_upper": ("arm_upper", np.eye(4), []), "arm_fore": ("arm_fore", np.eye(4), ["arm_upper", "servo_elbow"])}
    mir = np.diag([1.0, -1.0, 1.0, 1.0]); mir[1, 3] = 2 * 36.0          # 오른다리 로컬 y' -> 72 - y' = 왼다리
    other_leg = to_mf(trimesh.util.concatenate([m.copy().apply_transform(mir) for n, (l, m) in it.items()
                                                 if l in ("yaw", "roll", "thigh", "shank", "ankle", "foot")]))
    torso = mf.Manifold.cube([163.0, 150.0, 110.5]).translate([-93.0, -75.0, 223.5])   # 몸통 겉 x −93..70, |y| ≤ 75, z 223.5..334
    for part, (iname, Mx, others) in where.items():
        tgt = [(iname, to_mf(it[iname][1]))] + [(o, to_mf(it[o][1])) for o in others]
        tgt.append(("torso_side", torso) if part.startswith("arm") else ("left_leg", other_leg))
        bad = []
        for i, (k, p, d, mate) in enumerate(P[part]):
            p = np.array(p); d = np.array(d)
            top = p - d * (2.0 if k == "M2.5x8" else 0.0)
            # M2.5: Ø6 · M2 (Ø4.8 카운터보어 · 혼 쪽 빈 곳을 지남): Ø4 드라이버 대
            sol = cyl(tuple(top), tuple(-d), 3.0 if k == "M2.5x8" else 2.0, 60.0)
            c = to_mesh(sol); c.apply_transform(Mx); cm = to_mf(c)
            hit = [(n, round(ivol(cm, t), 1)) for n, t in tgt if ivol(cm, t) > THR]
            if hit:
                bad.append((i, k, tuple(np.round(p, 1)), hit))
        print(f"드라이버 길 {part:9s} 나사 {len(P[part])}: {'막힘 없음' if not bad else bad}")


def run_support():
    import support
    fs = []
    for n, fn in {**L.PARTS, **A.PARTS}.items():
        m = to_mesh(fn())
        u = {**L.PRINT_UP, **A.PRINT_UP}[n]
        R = trimesh.geometry.align_vectors(u, [0, 0, 1]); m.apply_transform(R)
        m.apply_translation(-m.bounds[0])
        f = os.path.join(TMP, f"print_{n}.stl"); m.export(f); fs.append(f)
    with ProcessPoolExecutor(len(fs)) as ex:
        R = list(ex.map(support.check, fs))
    for r in R:
        print(f"서포트 {r['part']:16s} {r['need']:7.1f} mm2 {'필요' if r['support'] else '  - '} 크기 {r['size']} {r['cm3']} cm3 닫힘 {r['tight']} {r['worst']}")


def run_sym():
    from build123d import Plane
    for n, fn in {**L.PARTS, **A.PARTS}.items():
        if n.startswith("foot"):
            continue
        s = fn()
        if n == "arm_upper":
            mir = s.mirror(Plane.YZ)
        elif n == "arm_fore":
            from build123d import Pos
            mir = Pos(0, 2 * A.YC, 0) * s.mirror(Plane.XZ)
        else:
            mir = s.mirror(Plane.XZ)
        x = s.volume + mir.volume - 2 * (s & mir).volume
        print(f"대칭 {n:10s} 거울과 다른 부피 {x:.2f} mm3")


if __name__ == "__main__":
    what = sys.argv[1:] or ["sym", "support", "zero", "slide", "driver", "range"]
    for w in what:
        globals()[f"run_{w}"]()
