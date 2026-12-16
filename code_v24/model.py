"""키로 v24 조립 모델 — 부품 · 서보 · 전장품을 링크에 얹고 관절 트리를 정한다.
메시는 /raid/kiro-ai/kiro_v24/cache 에 형상 코드 내용으로 이름 지어 둔다(코드가 바뀌면 새로 만든다)."""
import os, sys, hashlib, pickle, functools, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
CACHE = os.environ.get("KIRO_V24_CACHE", "/raid/kiro-ai/kiro_v24/cache"); os.makedirs(CACHE, exist_ok=True)
HIP, ARM = 36.0, 102.0
Z = dict(yaw=213.0, roll=198.45, pitch=144.87, knee=49.87, ankle=-45.13, shoulder=306.0, elbow=196.0, neck=339.0)
FLOOR = -80.13

# 이름: (부모, 자식, 축, 점, 아래 · 위 한계(도) — v23 시뮬과 같은 값)
def _joints():
    J = {}
    for S, s in (("R", -1), ("L", 1)):
        y = s * HIP
        m = (lambda a, b: (a, b)) if S == "R" else (lambda a, b: (-b, -a))
        J[f"{S}_hip_yaw"] = ("torso", f"{S}_hip_yaw_link", "z", (0, y, Z["yaw"]), m(-14.9, 20))
        J[f"{S}_hip_roll"] = (f"{S}_hip_yaw_link", f"{S}_hip_roll_link", "x", (0, y, Z["roll"]), m(-25, 2))
        J[f"{S}_hip_pitch"] = (f"{S}_hip_roll_link", f"{S}_thigh", "y", (0, y, Z["pitch"]), (-117, 113))
        J[f"{S}_knee"] = (f"{S}_thigh", f"{S}_shank", "y", (0, y, Z["knee"]), (0, 117))
        J[f"{S}_ankle_pitch"] = (f"{S}_shank", f"{S}_ankle_link", "y", (0, y, Z["ankle"]), (-75, 30))
        J[f"{S}_ankle_roll"] = (f"{S}_ankle_link", f"{S}_foot", "x", (0, y, Z["ankle"]), (-20, 20))
    J["head_nod"] = ("torso", "head", "y", (0, 0, Z["neck"]), (-20, 28))
    for S, s in (("R", -1), ("L", 1)):
        J[f"{S}_arm_swing"] = ("torso", f"{S}_arm", "y", (0, s * 85, Z["shoulder"]), (-110, 110))
        J[f"{S}_elbow"] = (f"{S}_arm", f"{S}_forearm", "y", (0, s * ARM, Z["elbow"]), (-130, 130))
    return J
JOINTS = _joints()
LINKS = ["torso"] + [j[1] for j in JOINTS.values()]
CHILD = {j[1]: n for n, j in JOINTS.items()}

COLOR = dict(leg_yaw=(.20, .24, .32), leg_roll=(.20, .24, .32), leg_link=(.97, .97, .97), leg_ankle=(.20, .24, .32), foot_R=(.05, .19, .38), foot_L=(.05, .19, .38), pelvis=(.05, .19, .38), hatch=(.05, .19, .38),
             tray=(.55, .56, .60), chest=(.97, .97, .97), back_panel=(.97, .97, .97), deck=(.97, .97, .97), bushing_6805=(.55, .56, .60), head_shell=(0, .68, .94), face=(.97, .97, .97),
             face_back=(.05, .19, .38), ear=(.05, .19, .38), arm_upper=(0, .68, .94), arm_fore=(.97, .97, .97), servo=(.12, .12, .13), horn=(.45, .46, .50), elec=(.15, .55, .30),
             steel=(.70, .72, .75), rubber=(.10, .10, .10))          # v23 색 배치(흰 셔츠 · 남색 반바지 · 하늘색 머리 · 위팔 · 정강이)
SHANK_COLOR = (0, .68, .94)


def servo_frames():
    """서보 17개: 이름 -> (몸이 붙는 링크, 혼이 붙는 링크, ServoFrame)."""
    from lib import ServoFrame as F
    S17 = {}
    for S, s in (("R", -1), ("L", 1)):
        y = s * HIP; out = "-y" if s < 0 else "+y"
        S17[f"{S}_hip_yaw"] = ("torso", f"{S}_hip_yaw_link", F((0, y, 253), "-z", "-x"))
        S17[f"{S}_hip_roll"] = (f"{S}_hip_yaw_link", f"{S}_hip_roll_link", F((0, y, Z["roll"]), "+x", "-z"))
        S17[f"{S}_hip_pitch"] = (f"{S}_hip_roll_link", f"{S}_thigh", F((0, y, Z["pitch"]), out, "-z"))
        S17[f"{S}_knee"] = (f"{S}_thigh", f"{S}_shank", F((0, y, Z["knee"]), out, "+z"))
        S17[f"{S}_ankle_pitch"] = (f"{S}_shank", f"{S}_ankle_link", F((0, y, Z["ankle"]), out, "+z"))
        S17[f"{S}_ankle_roll"] = (f"{S}_ankle_link", f"{S}_foot", F((-51, y, Z["ankle"]), "+x", "+z"))
        S17[f"{S}_arm_swing"] = ("torso", f"{S}_arm", F((0, s * 66, Z["shoulder"]), out, "-x"))
        S17[f"{S}_elbow"] = (f"{S}_arm", f"{S}_forearm", F((0, s * ARM, Z["elbow"]), out, "+z"))
    S17["head_nod"] = ("torso", "head", F((0, 0, Z["neck"]), "-y", "-x"))
    return S17


def placements():
    """출력 부품: (부품, 링크, 4x4 변환)."""
    T = trimesh.transformations.translation_matrix; R = lambda: trimesh.transformations.rotation_matrix(np.pi, [0, 0, 1])
    P = []
    for S, s in (("R", -1), ("L", 1)):
        y = s * HIP
        P += [("leg_yaw", f"{S}_hip_yaw_link", T((0, y, 0))), ("leg_roll", f"{S}_hip_roll_link", T((0, y, 0))),
              ("leg_link", f"{S}_thigh", T((0, y, Z["knee"]))), ("leg_link", f"{S}_shank", T((0, y, Z["ankle"]))),
              ("leg_ankle", f"{S}_ankle_link", T((0, y, 0))), (f"foot_{S}", f"{S}_foot", T((0, y, 0)))]
        P += [("arm_upper", f"{S}_arm", np.eye(4) if s > 0 else R()),
              ("arm_fore", f"{S}_forearm", np.eye(4) if s > 0 else R()),
              ("ear", "head", np.eye(4) if s > 0 else R())]
    P += [(n, "torso", np.eye(4)) for n in ("pelvis", "hatch", "tray", "chest", "back_panel", "deck")]
    P += [(n, "head", np.eye(4)) for n in ("head_shell", "face", "face_back")]
    return P


def modules():
    import legs, arms, torso, head
    return legs, arms, torso, head


def part_fns():
    legs, arms, torso, head = modules()
    F = {}
    for m in (legs, arms, torso, head):
        F.update(m.PARTS)
    F.pop("foot", None); F["foot_R"] = lambda: legs.foot("R"); F["foot_L"] = lambda: legs.foot("L")
    return F


def print_up():
    U = {}
    for m in modules():
        U.update(m.PRINT_UP)
    U.setdefault("foot_R", U.get("foot", (0, 0, 1))); U.setdefault("foot_L", U.get("foot", (0, 0, 1)))
    return U


def screws():
    S = {}
    for m in modules():
        S.update(getattr(m, "SCREWS", {}))
    return S


def _src_key():
    h = hashlib.sha1()
    for f in ("lib.py", "legs.py", "arms.py", "torso.py", "head.py", "hardware.py"):
        h.update(open(os.path.join(HERE, f), "rb").read())
    h.update(open(os.path.abspath(__file__), "rb").read()); return h.hexdigest()[:12]


def to_mesh(solid, tol=0.05, ang=0.25):
    from build123d import export_stl
    import tempfile
    fd, p = tempfile.mkstemp(suffix=".stl", dir=CACHE); os.close(fd)
    export_stl(solid, p, tolerance=tol, angular_tolerance=ang)
    m = trimesh.load(p, force="mesh"); os.unlink(p); m.merge_vertices()
    return m


@functools.lru_cache(1)
def load():
    """{'parts': {이름: 메시}, 'items': [(링크, 이름, 종류, 메시(0 자세 세계), 색, 질량 g 또는 None)]}."""
    f = os.path.join(CACHE, f"model_{_src_key()}.pkl")
    if os.path.exists(f):
        return pickle.load(open(f, "rb"))
    import hardware
    parts = {n: to_mesh(fn()) for n, fn in part_fns().items()}
    items = []
    for n, ln, M in placements():
        m = parts[n].copy(); m.apply_transform(M)
        items.append((ln, n, "print", m, SHANK_COLOR if ln.endswith("shank") else COLOR[n], None))
    for n, (body, horn, F) in servo_frames().items():
        items.append((body, f"servo_{n}", "servo", to_mesh(F.body()), COLOR["servo"], 59.0))
        items.append((horn, f"horn_{n}", "horn", to_mesh(F.horn()), COLOR["horn"], 3.1))
        items.append((horn, f"idler_{n}", "horn", to_mesh(F.idler()), COLOR["horn"], 3.1))
    for n, (ln, sol, g) in hardware.HW.items():
        items.append((ln, n, "elec", to_mesh(sol), COLOR["steel" if "bearing" in n else "elec"], g))
    import legs                                                                # 고무 패드 Ø12 × 6(사는 것, 발바닥에 붙임, 0.8 g 씩)
    for S, sy in (("R", -1), ("L", 1)):
        for k, (x, y) in enumerate(legs.FOOT_PADS):
            c = trimesh.creation.cylinder(radius=6.0, height=6.0, sections=48)
            c.apply_translation((x, sy * HIP + (y if S == "R" else -y), legs.FLOOR_Z0 - 3.0))
            items.append((f"{S}_foot", f"pad_{S}{k}", "rubber", c, COLOR["rubber"], 0.8))
    R = dict(parts=parts, items=items)
    pickle.dump(R, open(f, "wb"))
    return R


def path(ln):
    p = []
    while ln in CHILD:
        p.append(CHILD[ln]); ln = JOINTS[CHILD[ln]][0]
    return p[::-1]


AX = dict(x=[1, 0, 0], y=[0, 1, 0], z=[0, 0, 1])


def pose(ln, q):
    M = np.eye(4)
    for j in path(ln):
        _, _, ax, p, _ = JOINTS[j]
        M = M @ trimesh.transformations.rotation_matrix(np.radians(q.get(j, 0.0)), AX[ax], p)
    return M


if __name__ == "__main__":
    R = load()
    for n, m in R["parts"].items():
        print(f"{n:14s} {m.volume/1000:7.1f} cm3 닫힘 {m.is_watertight} bbox {m.bounds.round(1).tolist()}")
    print("부품 수", sum(i[2] == "print" for i in R["items"]), "서보", sum(i[2] == "servo" for i in R["items"]))
