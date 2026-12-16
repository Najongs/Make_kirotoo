"""몸통 · 머리 검사 (torso.py · head.py · hardware.py):
① 부품마다 부피 · 솔리드 수 · 출력 크기(판 위에서 돌려 놓은 가장 작은 네모, 220 × 220 × 220 안)
② 0 자세 겹침 부피(manifold3d) — 출력 부품 · 전장품 · 서보(몸 · 혼 · 아이들러) · 다리 허브 자리
③ 끼우는 길: 요 서보 · tray · chest · deck 묶음 · 머리 묶음을 위에서 2 mm 씩 내리며 겹침
④ 머리 끄덕임(y 축, (0,0,339)) 1° 씩 — 닿기 시작하는 각
⑤ 드라이버 길: 나사마다 머리 쪽 Ø6 × 60 원기둥이 그 조립 단계에 이미 있는 것과 닿는지
⑥ 서포트(support.py 같은 잣대: 다리 놓기 10 · 한쪽 턱 1.5, 출력 방향으로 돌린 STL)
⑦ 무게(출력 부피) v3 와 비교
쓰기: python check_torso_head.py [--no-support] [--png]"""
import os, sys, json, itertools, numpy as np, trimesh
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
TMP = os.environ.get("KIRO_TORSO_TMP", "/raid/kiro-ai/kiro_v24/torso_tmp")
STL = os.path.join(TMP, "stl"); os.makedirs(STL, exist_ok=True)
V3 = {"torso": 488.0, "head": 383.0}            # v3 출력 부피 cm³ (과제 명세)


def to_mesh(solid, tol=0.05, ang=0.2):
    from build123d import export_stl
    import tempfile
    fd, p = tempfile.mkstemp(suffix=".stl", dir=TMP); os.close(fd)
    export_stl(solid, p, tolerance=tol, angular_tolerance=ang)
    m = trimesh.load(p, force="mesh"); os.unlink(p); m.merge_vertices()
    return m


def build():
    import torso as T, head as H, hardware as HW
    from lib import cyl, cut, fuse
    from build123d import Cone, Plane, Align
    items = {}                                   # 이름 -> (종류, 링크, 메시)
    for mod, link in ((T, "torso"), (H, "head")):
        for n, fn in mod.PARTS.items():
            if n == "bushing_6805":
                continue
            items[n] = ("print", link, to_mesh(fn()))
    eR = items.pop("ear")[2]
    items["ear_L"] = ("print", "head", eR)
    m = eR.copy(); m.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [0, 0, 1])); items["ear_R"] = ("print", "head", m)
    for n, (ln, s, g) in HW.HW.items():
        items[n] = ("elec", ln, to_mesh(s))
    sv = {"yaw_R": T.YAW[-1], "yaw_L": T.YAW[1], "shoulder_R": T.SHO[-1], "shoulder_L": T.SHO[1], "neck": T.NECK}
    for n, F in sv.items():
        items[f"servo_{n}"] = ("servo", "torso", to_mesh(F.body()))
        hl = "head" if n == "neck" else ("arm" if n.startswith("shoulder") else "leg")
        items[f"horn_{n}"] = ("horn", hl, to_mesh(F.horn()))
        items[f"idler_{n}"] = ("horn", hl, to_mesh(F.idler()))
    for s, S in ((-1, "R"), (1, "L")):          # 다리 허브 자리(leg_yaw 의 몸통 쪽 끝, DESIGN 4.1): 허브 r 12.1 · 받침 r 14.5 · 45° 원뿔
        y = 36.0 * s
        hub = cut(cyl((0, y, 225.9), "z", 12.1, 234.0 - 225.9), cyl((0, y, 225.0), "z", 4.5, 10.0))
        cone = Plane(origin=(0, y, 210.1), z_dir=(0, 0, 1)) * Cone(14.5 + 12.4, 14.5, 12.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
        items[f"leghub_{S}"] = ("leg", "leg", to_mesh(fuse(hub, cyl((0, y, 222.5), "z", 14.5, 3.4), cone)))
    return items, T, H


def inter_vol(a, b):
    la, ha = a.bounds; lb, hb = b.bounds
    if (la > hb - 0.01).any() or (lb > ha - 0.01).any():
        return 0.0
    try:
        r = trimesh.boolean.intersection([a, b], engine="manifold")
        return float(r.volume) if r is not None and len(r.faces) else 0.0
    except Exception:
        return float("nan")


def _pair(args):
    na, a, nb, b = args
    return na, nb, inter_vol(a, b)


def overlaps(items, names=None, tol=0.5):
    names = names or list(items)
    jobs = []
    for na, nb in itertools.combinations(names, 2):
        ka, kb = items[na][0], items[nb][0]
        if ka != "print" and kb != "print":
            continue
        jobs.append((na, items[na][2], nb, items[nb][2]))
    with ProcessPoolExecutor(16) as ex:
        res = list(ex.map(_pair, jobs, chunksize=4))
    return [(a, b, round(v, 2)) for a, b, v in res if not v < tol]


def moved(m, d):
    m = m.copy(); m.apply_translation(d); return m


def union(ms):
    return trimesh.boolean.union(ms, engine="manifold") if len(ms) > 1 else ms[0]


def insertion(items, moving, fixed, dz=2.0, n=40):
    """moving 묶음을 위에서 내림(+z 로 k·dz 띄운 자리마다 고정된 것과 겹침)."""
    M = union([items[x][2] for x in moving]); F = [(x, items[x][2]) for x in fixed]
    bad = []
    for k in range(1, n + 1):
        mm = moved(M, (0, 0, k * dz))
        for nf, f in F:
            v = inter_vol(mm, f)
            if v > 0.5:
                bad.append((k * dz, nf, round(v, 1)))
    return bad


def nod(items, head, body, lo=-45, hi=55):
    H = union([items[x][2] for x in head]); B = union([items[x][2] for x in body])
    def hit(a):
        m = H.copy(); m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(a), [0, 1, 0], [0, 0, 339.0]))
        return inter_vol(m, B)
    p0 = trimesh.transformations.rotation_matrix(np.radians(10), [0, 1, 0], [0, 0, 339.0]) @ [64, 0, 365, 1]
    assert p0[2] < 365, "끄덕임 부호: + 가 앞으로 숙임이어야 함"
    first = {}
    for sg, end in ((1, hi), (-1, lo)):
        a = 0
        while abs(a) < abs(end):
            a += sg
            v = hit(a)
            if v > 0.5:
                # 0.1° 까지 좁힘
                b = a - sg
                for _ in range(10):
                    if hit(b + sg * 0.1) > 0.5:
                        break
                    b += sg * 0.1
                first[sg] = (round(b, 1), round(v, 1))
                break
        else:
            first[sg] = (None, 0)
    rng = [hit(a) for a in range(-20, 29)]
    return first, max(rng)


def driver(items, specs, steps, r=3.0, L=60.0):
    """나사 머리 뒤쪽 Ø6 × 60 원기둥이 그 단계에 있는 것과 닿는 부피."""
    from build123d import Cylinder, Plane, Align
    out = []
    for part, lst in specs.items():
        for kind, h, d, mate in lst:
            h, d = np.array(h), np.array(d)
            off = 3.5 if mate.startswith("horn:") else 0.3            # 혼 나사는 머리 자리(Ø4.8) 밖에서부터
            p0 = h - d * off
            c = trimesh.creation.cylinder(radius=r, segment=[p0, p0 - d * L], sections=24)
            present = steps(part, mate)
            hits = [(n, round(inter_vol(c, items[n][2]), 1)) for n in present if n in items]
            hits = [x for x in hits if x[1] > 0.5]
            out.append((part, kind, tuple(np.round(h, 1)), mate, hits))
    return out


# 조립 순서: ① 요 서보 ② 배터리 · OpenCR ③ tray + 젯슨 ④ chest ⑤ deck 묶음 ⑥ 팔 ⑦ back_panel ⑧ 머리
S1 = ["pelvis", "bearing_6805_R", "bearing_6805_L", "servo_yaw_R", "servo_yaw_L", "horn_yaw_R", "horn_yaw_L", "idler_yaw_R", "idler_yaw_L"]
S2 = S1 + ["battery_motor", "battery_2s", "opencr", "opencr_ttl", "hatch"]
S3 = S2 + ["tray"]
S3J = S3 + ["jetson", "jetson_fan", "imu", "buck"]
S4 = S3J + ["chest"]
DECK_SUB = ["deck", "servo_shoulder_R", "servo_shoulder_L", "servo_neck", "switch_main", "switch_jetson", "dc_jack"]
S5 = S4 + DECK_SUB + ["horn_shoulder_R", "horn_shoulder_L", "idler_shoulder_R", "idler_shoulder_L"]
S7 = S5 + ["back_panel"]
HEAD = ["head_shell", "face", "face_back", "ear_L", "ear_R", "camera", "mic", "speaker"]
S8 = S7 + HEAD + ["horn_neck", "idler_neck"]


def steps(part, mate):
    if mate.startswith("servo:") and "hip_yaw" in mate: return S1
    if part == "hatch": return S2
    if part == "tray" and mate == "part:pelvis": return S3
    if part == "tray": return S3J
    if part == "pelvis" and mate == "part:chest": return S4
    if part == "deck": return DECK_SUB
    if part == "chest" and mate == "part:deck": return S5
    if part == "back_panel": return S7
    if mate.startswith("horn:"): return S8
    if part == "head_shell": return ["head_shell", "ear_L", "ear_R"]
    if part == "face": return ["head_shell", "face", "face_back", "ear_L", "ear_R", "camera", "mic", "speaker"]
    if part == "face_back": return ["face_back", "camera", "mic", "speaker"]
    return S8


def bed_fit(m, up):
    """출력 방향으로 돌려 판 위 가장 작은 네모(돌림 허용)와 높이."""
    import shapely.geometry as sg
    R = trimesh.geometry.align_vectors(np.array(up, float), [0, 0, 1])
    v = trimesh.transform_points(m.vertices, R)
    h = v[:, 2].max() - v[:, 2].min()
    hull = sg.MultiPoint(v[:, :2]).convex_hull
    rect = hull.minimum_rotated_rectangle
    xy = np.array(rect.exterior.coords)[:4]
    a, b = np.linalg.norm(xy[1] - xy[0]), np.linalg.norm(xy[2] - xy[1])
    return sorted((a, b)), h, R


def export_print(name, m, up):
    _, _, R = bed_fit(m, up)
    mm = m.copy(); mm.apply_transform(R); mm.apply_translation(-mm.bounds[0])
    p = os.path.join(STL, f"{name}.stl"); mm.export(p); return p


def picture(items, path, angles=(0,)):
    sys.path.insert(0, TMP)
    import render
    COL = {"print": (0.35, 0.6, 0.9), "elec": (0.2, 0.65, 0.35), "servo": (0.25, 0.25, 0.28), "horn": (0.75, 0.77, 0.8), "leg": (0.9, 0.6, 0.2)}
    PC = {"chest": (0.91, 0.35, 0.15), "deck": (0.95, 0.5, 0.2), "back_panel": (0.91, 0.35, 0.15), "face": (0.97, 0.97, 0.97),
          "face_back": (0.1, 0.15, 0.3), "ear_L": (0.91, 0.35, 0.15), "ear_R": (0.91, 0.35, 0.15), "tray": (0.6, 0.6, 0.65),
          "pelvis": (0.15, 0.3, 0.55), "hatch": (0.15, 0.3, 0.55), "head_shell": (0.1, 0.65, 0.92)}
    ms = [(it[2], PC.get(n, COL[it[0]])) for n, it in items.items()]
    render.render(ms, path, ["iso", "iso2", "front", "side"], "몸통 · 머리 조립 (0 자세)")


if __name__ == "__main__":
    items, T, H = build()
    R = {}
    # ① 부품
    rows = []
    for mod in (T, H):
        for n, fn in mod.PARTS.items():
            s = fn(); m = to_mesh(s)
            foot, h, _ = bed_fit(m, mod.PRINT_UP[n])
            k = {"M2.5x8": 0, "M2x5": 0}
            for v in mod.SCREWS.get(n, []): k[v[0]] += 1
            rows.append(dict(part=n, cm3=round(s.volume / 1000, 1), solids=len(s.solids()), valid=bool(s.is_valid),
                             watertight=bool(m.is_watertight), bed=[round(foot[0]), round(foot[1]), round(h)],
                             fits=bool(foot[1] <= 220 and h <= 220), m25=k["M2.5x8"], m2=k["M2x5"]))
            export_print(n, m, mod.PRINT_UP[n])
    R["parts"] = rows
    for r in rows:
        print(f"{r['part']:13s} {r['cm3']:6.1f} cm3  솔리드 {r['solids']}  유효 {r['valid']}  닫힘 {r['watertight']}  "
              f"판 {r['bed'][0]}×{r['bed'][1]} 높이 {r['bed'][2]} {'들어감' if r['fits'] else '넘침'}  M2.5x8 {r['m25']} M2x5 {r['m2']}")
    tv = sum(r["cm3"] for r in rows if r["part"] in ("pelvis", "hatch", "tray", "chest", "back_panel", "deck"))
    hv = sum(r["cm3"] * (2 if r["part"] == "ear" else 1) for r in rows if r["part"] in ("head_shell", "face", "face_back", "ear"))
    R["weight"] = dict(torso=round(tv, 1), head=round(hv, 1), v3=V3)
    print(f"⑦ 무게: 몸통 {tv:.1f} cm3 (v3 {V3['torso']}), 머리(귀 2) {hv:.1f} cm3 (v3 {V3['head']})")
    # ② 겹침
    ov = overlaps(items)
    R["overlap0"] = ov
    print("② 0 자세 겹침 >0.5 mm3:", ov if ov else "없음")
    # ③ 끼우는 길
    ins = {
        "yaw_servo": insertion(items, ["servo_yaw_R", "horn_yaw_R", "idler_yaw_R", "servo_yaw_L", "horn_yaw_L", "idler_yaw_L"],
                               ["pelvis", "bearing_6805_R", "bearing_6805_L"], n=30),
        "tray": insertion(items, ["tray"], [x for x in S2 if x != "hatch"], n=20),
        "chest": insertion(items, ["chest"], S3J, n=40),
        "deck": insertion(items, DECK_SUB, S4, n=40),
        "head": insertion(items, HEAD, S7 + ["horn_neck", "idler_neck"], n=40),      # 혼 · 아이들러는 서보에 붙어 있고 포크 홈이 그 위로 내려옴
    }
    R["insertion"] = ins
    for k, v in ins.items():
        print(f"③ 끼우는 길 {k}: {'겹침 없음' if not v else v[:6]}")
    # ④ 끄덕임
    body = ["deck", "chest", "back_panel", "servo_neck", "servo_shoulder_R", "servo_shoulder_L", "horn_shoulder_R", "horn_shoulder_L",
            "idler_shoulder_R", "idler_shoulder_L", "switch_main", "switch_jetson", "dc_jack", "opencr"]
    first, inrange = nod(items, HEAD, body)
    R["nod"] = dict(first_forward=first[1], first_back=first[-1], max_overlap_in_range=round(inrange, 2))
    print(f"④ 끄덕임: 앞으로 닿기 시작 {first[1]}, 뒤로 {first[-1]}, −20..+28 안 최대 겹침 {inrange:.2f} mm3")
    # ⑤ 드라이버
    allS = {}
    for mod in (T, H):
        for k, v in mod.SCREWS.items(): allS.setdefault(k, []).extend(v)
    dr = driver(items, allS, steps)
    R["driver"] = [d for d in dr if d[4]]
    print(f"⑤ 드라이버 길: 나사 {len(dr)} 개 중 막힌 것 {len(R['driver'])}")
    for d in R["driver"]:
        print("   ", d)
    # ⑥ 서포트
    if "--no-support" not in sys.argv:
        import support as SUP
        fs = sorted(os.path.join(STL, f) for f in os.listdir(STL) if f.endswith(".stl"))
        with ProcessPoolExecutor(12) as ex:
            sup = list(ex.map(SUP.check, fs))
        R["support"] = sup
        for s in sup:
            print(f"⑥ 서포트 {s['part']:13s} {s['need']:7.1f} mm2 {'필요' if s['support'] else '없음'} {s['worst']}")
    if "--png" in sys.argv:
        picture(items, os.path.join(TMP, "assembly.png"))
    json.dump(R, open(os.path.join(TMP, "check_torso_head.json"), "w"), ensure_ascii=False, indent=1, default=str)
