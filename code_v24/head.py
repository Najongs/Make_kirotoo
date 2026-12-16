"""키로 v24 머리 — head_shell · face · face_back · ear (build123d, 세계 좌표 0 자세, 목 축 (0,0,339)).
치수 정본은 out24/DESIGN_v24.md 4.4. 나사는 torso.py 와 같은 방식(screw → 구멍 · SCREWS 를 같은 값에서)."""
import os, sys, math, functools
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build123d import Plane, Pos, RectangleRounded, Circle, Face, Wire, Vector, Part, loft, extrude
from lib import (FORK_IN, FORK_T, FORK_OUT, GROOVE_W, GROOVE_D, M2_CLR, M2_CB, M2_FLOOR, M25_CLR, M25_TAP, box, prism, cyl,
                 tear, fuse, cut, vec)
import torso as T
import hardware as HWM

PRINT_UP = {"head_shell": (1, 0, 0), "face": (-1, 0, 0), "face_back": (-1, 0, 0), "ear": (0, -1, 0)}
NECK = T.NECK
ZC, HW_, HH, HR = 450.0, 100.0, 85.0, 66.0       # 머리 yz 둥근 네모: 가운데 z 450, 반폭 100, 반높이 85, 모서리 66
# 겉 x 마디(x, 들임): 뒤 x −70 에서 14 (45°), 앞은 46 → 64 에서 16 을 세 마디(기울기 0.5 · 0.83 · 1)로
X_OUT = [(-70.0, 14.0), (-56.0, 0.0), (46.0, 0.0), (49.0, 1.5), (52.0, 4.0), (64.0, 16.0)]
# 안 x 마디: 벽 2.2(뒷벽 2.4) — 기울어진 마디는 겉과 나란히 법선 두께 2.2
X_IN = [(-67.6, 14.71), (-55.09, 2.2), (45.48, 2.2), (47.8, 3.36), (50.4, 5.5), (65.0, 20.11)]
FACE_X = (61.0, 64.0)                             # face 두께 3, 앞면이 머리 앞 끝과 같은 면
FACE_HY, FACE_HZ, FACE_R = 80.5, 65.5, 46.5       # 머리 앞 구멍(안 반폭 80.89)에 0.4 틈
EYE = (37.5, 453.0, 20.8, 40.8)                   # 눈: 가운데 y, z, 폭, 높이
MOUTH = (0.0, 450.0, 24.5, 5.5, 18.5)             # 입: 가운데 y, z, 원호 반지름, 띠 폭, 끝 |y|
FB_X = (HWM.FB_BACK, FACE_X[0])                   # face_back 판 x 58.6..61
FB_BOX = (-53.0, 53.0, 406.0, 478.0, 12.0)
EAR_Y = (100.0, 122.0)
EAR_R = 30.0
EAR_POSTS = (-15.0, 15.0)                         # 귀 나사 기둥 x (z 450), x 대칭
EAR_PAD_T = 3.5                                   # 머리 안 덧살: 판 3.5 → 귀 기둥 물림 4.5
FACE_SCREWS = [(sy * 63.7, ZC + sz * 48.7) for sy in (-1, 1) for sz in (-1, 1)]


def hrr(d, x):
    return Plane.YZ.offset(x) * Pos(0, ZC) * RectangleRounded(2 * (HW_ - d), 2 * (HH - d), HR - d)


def hloft(secs, grow=0.0):
    return Part(loft([hrr(d - grow, x) for x, d in secs], ruled=True).wrapped)


# ---------------------------------------------------------------- 나사
SPECS = []


def screw(part, mate, kind, head, d, clr, tap=0.0, tap_d=None):
    d = vec(d).normalized()
    SPECS.append(dict(part=part, mate=mate, kind=kind, head=vec(head), d=d, clr=clr, tap=tap,
                      tap_d=tap_d or (M25_TAP if kind == "M2.5x8" else T.M2_TAP)))


def holes(part, mate_name=None):
    old = T.SPECS[:]
    try:
        T.SPECS[:] = SPECS
        out = T.holes(part, PRINT_UP[part])
        if mate_name:                                  # 귀: 왼쪽 기록(part:ear_L)으로 탭
            for s in SPECS:
                if s["mate"] == mate_name:
                    out.append(tear(s["head"] + s["d"] * (s["clr"] - 0.6), s["d"], s["tap_d"] / 2, s["tap"] + 0.6, PRINT_UP[part]))
        return out
    finally:
        T.SPECS[:] = old


# face → head_shell 귀퉁이 받침 4 (앞에서)
for y, z in FACE_SCREWS:
    screw("face", "part:head_shell", "M2.5x8", (FACE_X[1], y, z), (-1, 0, 0), 3.0 + 0.5, 6.0)
# head_shell → 귀 기둥 2 씩(머리 안에서 바깥으로)
for s in (-1, 1):
    for x in EAR_POSTS:
        screw("head_shell", f"part:ear_{'L' if s > 0 else 'R'}", "M2.5x8", (x, s * (HW_ - EAR_PAD_T), ZC), (0, s, 0),
              EAR_PAD_T + 0.5, 6.0)
# head_shell 목 포크 → 혼(side +1, −y) · 아이들러(side −1, +y) M2 × 5, 홈 쪽(−z) 하나 빼고 3 씩
FORK_SKIP = Vector(0, 0, -1)
for side in (1, -1):
    n = NECK.zs * side
    for a in (0, 90, 180, 270):
        r = NECK.xs * math.cos(math.radians(a)) + NECK.ys * math.sin(math.radians(a))
        if r.dot(FORK_SKIP) > 0.9:
            continue
        screw("head_shell", "horn:head_nod" if side > 0 else "horn:head_nod:idler", "M2x5",
              NECK.o + r * 8.0 + n * (FORK_IN + M2_FLOOR), n * -1, M2_FLOOR + 0.5)
# 카메라 Pi v2 → face_back 기둥 M2 × 5 (기판 뒤에서)
for y, z in HWM.CAM_HOLES:
    screw("face_back", "elec:camera", "M2x5", (HWM.CAM_BOARD_X[0], y, z), (1, 0, 0), 1.0, 4.5)

SCREWS = T.screws_dict(SPECS)


def fork_holes():
    """혼 나사: 관통 Ø2.4 + 머리 자리 Ø4.8 (머리 밑 살 2.2) — SPECS 의 같은 점에서."""
    up = PRINT_UP["head_shell"]
    out = []
    for s in SPECS:
        if s["kind"] != "M2x5" or s["part"] != "head_shell":
            continue
        n = s["d"] * -1
        out.append(tear(s["head"] - n * (M2_FLOOR + 0.5), n, M2_CLR / 2, FORK_T + 1.0, up))
        out.append(tear(s["head"], n, M2_CB / 2, FORK_T - M2_FLOOR + 6.0, up))
    return out


# ---------------------------------------------------------------- head_shell
FORK_C = 339.0 - 12.0 * math.sqrt(2)              # 포크 뒤 45° 비탈: x + z = 322.03 (축 둘레 r 12 에 접함)


def fork(s):
    """목 포크 판 |y| 19..24.5, 축 둘레 r 12, 뒤 가장자리 45°(출력 때 아래), 위는 머리 바닥 속까지."""
    t = (-12 / math.sqrt(2), 339.0 - 12 / math.sqrt(2))
    pts = [(FORK_C - 368.0, 368.0), (FORK_C - 365.0, 365.0), t, (0.0, 339.0), (12.0, 339.0), (12.0, 368.0)]
    y0, y1 = sorted((s * FORK_IN, s * FORK_OUT))
    return fuse(prism(pts, "y", y0, y1), cyl((0, y0, 339.0), "y", 12.0, FORK_T))


def groove(s):
    """포크 안쪽 면 홈(폭 11.4 · 깊이 2.4, 아래로 열림) + 출력 위(+x) 쪽 45° 비탈(한쪽 턱 없앰)."""
    side = -s                                        # NECK: 혼(side +1) 은 −y
    g = NECK.groove(side, (0, 0, -1), 22.0)
    yb = s * (FORK_IN + GROOVE_D)
    L = (GROOVE_D + 0.5) * math.sqrt(2)
    dv = Vector(1, -s, 0).normalized()
    rect = T.poly3([(-GROOVE_W / 2, yb, 339.0), (GROOVE_W / 2, yb, 339.0), (GROOVE_W / 2, yb, 316.0), (-GROOVE_W / 2, yb, 316.0)], dv, L)
    circ = Part(extrude(Plane(origin=(0, yb, 339.0), z_dir=(0, -s, 0)) * Circle(GROOVE_W / 2), amount=L, dir=dv).wrapped)
    return fuse(g, rect, circ)


def ear_pad(s, x):
    """귀 나사 자리 덧살 |y| 96.5..100, 출력 때 아래(−x) 로 뾰족."""
    return tear((x, s * (HW_ - EAR_PAD_T), ZC), (0, s, 0), 5.5, EAR_PAD_T + 1.0, (-1, 0, 0))


def face_corbel(y, z):
    """face 귀퉁이 받침: 윗면 x 61, 모서리 대각선 쪽 벽으로 45° 밑면, 나사 자리 두께 6.5."""
    cy, cz = (HW_ - HR) * (1 if y > 0 else -1), ZC + (HH - HR) * (1 if z > ZC else -1)     # 모서리 원 가운데
    u = Vector(0, y - cy, z - cz).normalized()
    v = Vector(1, 0, 0).cross(u)
    rs = math.hypot(y - cy, z - cz)
    r0 = rs - 4.5
    c = Vector(0, cy, cz)
    pts = []
    for r, x in ((r0, FACE_X[0]), (r0, FACE_X[0] - 2.0), (r0 + 40.0, FACE_X[0] - 42.0), (r0 + 40.0, FACE_X[0])):
        p = c + u * r - v * 4.5
        pts.append((x, p.Y, p.Z))
    return T.poly3(pts, v, 9.0)


@functools.lru_cache(None)
def head_outer(grow=0.0):
    return hloft(X_OUT, grow)


@functools.lru_cache(None)
def head_shell():
    outer = head_outer()
    inner = hloft(X_IN)
    # 볏: z 553 까지, x −45..46, |y| ≤ 27, 앞뒤 45°, 속은 머리 안과 통함
    crest_o = fuse(prism([(-27.0, 526.0), (27.0, 526.0), (27.0, 545.0), (19.0, 553.0), (-19.0, 553.0), (-27.0, 545.0)], "x", -60, 60))
    crest_o = crest_o & prism([(-55.0, 525.0), (-45.0, 535.0), (-27.0, 553.0), (28.0, 553.0), (46.0, 535.0), (56.0, 525.0)], "y", -30, 30)
    crest_i = prism([(-24.8, 515.0), (24.8, 515.0), (24.8, 544.1), (18.1, 550.8), (-18.1, 550.8), (-24.8, 544.1)], "x", -60, 60)
    crest_i = crest_i & prism([(-51.89, 525.0), (-26.09, 550.8), (27.09, 550.8), (52.89, 525.0), (52.89, 515.0), (-51.89, 515.0)], "y", -30, 30)
    add = [outer, crest_o]
    for s in (-1, 1):
        add.append(fork(s))
        # 포크 뿌리: 바닥 안쪽 덧판(두께 5 까지, 뒤 끝 45°) + 바깥 쐐기(뒤 끝은 포크와 같은 45°)
        add.append(prism([(-46.0, 367.0), (15.0, 367.0), (15.0, 370.0), (-43.0, 370.0)], "y", *sorted((s * 18.0, s * 34.0))))
        wedge = prism([(s * 24.0, 365.6), (s * 32.0, 365.6), (s * 24.0, 357.6)], "x", -50.0, 12.0)
        add.append(wedge & prism([(FORK_C - 380.0, 380.0), (100.0, 380.0), (100.0, 300.0), (FORK_C - 300.0, 300.0)], "y", -40, 40))
    shell = cut(fuse(*add), inner, crest_i)
    pads = []
    for s in (-1, 1):
        for x in EAR_POSTS:
            pads.append(ear_pad(s, x))
    for y, z in FACE_SCREWS:
        pads.append(face_corbel(y, z))
    shell = fuse(shell, *[p & outer for p in pads])
    cuts = [prism([(-42.0, -18.0), (-2.0, -18.0), (16.0, 0.0), (-2.0, 18.0), (-42.0, 18.0)], "z", 360.0, 371.0)]   # 목 서보 창
    for c, h in ((0.0, 6.0), (-19.0, 6.0), (19.0, 6.0)):                     # 바닥 살 빼기(출력 위 +x 로 뾰족)
        cuts.append(prism([(20.0, c - h), (34.0, c - h), (34.0 + h, c), (34.0, c + h), (20.0, c + h)], "z", 360.0, 371.0))
    for s in (-1, 1):                                                         # 바닥 둥근 귀퉁이 살 빼기(출력 위 +x 로 뾰족)
        cuts.append(prism([(-40.0, s * 38.0), (4.0, s * 38.0), (8.0, s * 43.0), (4.0, s * 48.0), (-40.0, s * 48.0)], "z", 360.0, 372.0))
    for s in (-1, 1):
        cuts.append(groove(s))
    cuts += fork_holes()
    cuts += holes("head_shell")
    return cut(shell, *cuts)


# ---------------------------------------------------------------- face
def yz_prism(face2d, x0, x1):
    return Part(extrude(Plane.YZ.offset(x0) * face2d, amount=x1 - x0).wrapped)


def mouth_face():
    yc, zc, R, w, ye = MOUTH
    a = math.asin(ye / R)
    n = 24
    pts = []
    for i in range(n + 1):                                    # 바깥 원호(왼 → 오른)
        t = -a + 2 * a * i / n
        pts.append(((R + w / 2) * math.sin(t), zc - (R + w / 2) * math.cos(t)))
    for i in range(1, 12):                                    # 오른 끝 반원
        t = math.pi * i / 12
        cy, cz = R * math.sin(a), zc - R * math.cos(a)
        ang = a + t
        pts.append((cy + w / 2 * math.sin(ang), cz - w / 2 * math.cos(ang)))
    for i in range(n + 1):                                    # 안 원호(오른 → 왼)
        t = a - 2 * a * i / n
        pts.append(((R - w / 2) * math.sin(t), zc - (R - w / 2) * math.cos(t)))
    for i in range(1, 12):
        t = math.pi * i / 12
        cy, cz = -R * math.sin(a), zc - R * math.cos(a)
        ang = -a + math.pi + t
        pts.append((cy + w / 2 * math.sin(ang), cz - w / 2 * math.cos(ang)))
    return pts


@functools.lru_cache(None)
def face():
    plate = yz_prism(Pos(0, ZC) * RectangleRounded(2 * FACE_HY, 2 * FACE_HZ, FACE_R), *FACE_X)
    cuts = [yz_prism(Pos(sy * EYE[0], EYE[1]) * RectangleRounded(EYE[2], EYE[3], EYE[2] / 2 - 0.01), FACE_X[0] - 1, FACE_X[1] + 1)
            for sy in (-1, 1)]
    cuts.append(prism(mouth_face(), "x", FACE_X[0] - 1, FACE_X[1] + 1))
    cuts += holes("face")
    return cut(plate, *cuts)


# ---------------------------------------------------------------- face_back
@functools.lru_cache(None)
def face_back():
    """남색 판 하나(두께 2.4, 앞면 평평 → 앞면을 판에): face 의 눈 · 입 구멍 바닥이 남색으로 보인다(3 mm 안쪽).
    face 뒷면에 앞면 전체(약 7,000 mm²)를 접착한다 — 나사 자리를 두면 face 3 mm 로는 물림이 모자라 판을 귀퉁이까지 키워야 한다.
    뒤로만 자라는 것: 카메라 기둥 4(높이 5), 마이크 자리 울타리(높이 3), 스피커 고리(높이 8)."""
    y0, y1, z0, z1, r = FB_BOX
    x0, x1 = FB_X
    plate = yz_prism(Pos((y0 + y1) / 2, (z0 + z1) / 2) * RectangleRounded(y1 - y0, z1 - z0, r), x0, x1)
    add = [plate]
    for y, z in HWM.CAM_HOLES:
        add.append(cyl((x0, y, z), "-x", 3.0, x0 - HWM.CAM_BOARD_X[1]))      # Ø6 (M2 탭 둘레 벽 2.2)
    my, mz = HWM.MIC
    fence = cut(box(x0 - 3.0, x0, my - 9.1, my + 9.1, mz - 9.1, mz + 9.1), box(x0 - 4, x0 + 1, my - 6.9, my + 6.9, mz - 6.9, mz + 6.9),
                box(x0 - 4, x0 + 1, my - 3.0, my + 3.0, mz - 10, mz - 6))      # 아래 3 mm 케이블 틈
    add.append(fence)
    sy, sz, sd, _ = HWM.SPK
    add.append(cut(cyl((x0, sy, sz), "-x", sd / 2 + 2.6, 8.0), cyl((x0 + 1, sy, sz), "-x", sd / 2 + 0.4, 10.0)))
    fb = fuse(*add)
    ly, lz = HWM.CAM_LENS
    cuts = [cyl((x0, ly, lz), "x", 5.0, x1 - x0, 5.0 + (x1 - x0)),             # 렌즈 구멍 Ø10 → 앞으로 45° 넓어짐
            cyl((x0 - 1, my, mz), "x", 1.5, 5.0)]
    yc, zc, R = MOUTH[0], MOUTH[1], MOUTH[2]
    for a in (-36, -18, 0, 18, 36):                                           # 소리 구멍 Ø3, 입 원호 위
        t = math.radians(a)
        cuts.append(cyl((x0 - 1, R * math.sin(t), zc - R * math.cos(t)), "x", 1.5, 5.0))
    cuts += holes("face_back")
    return cut(fb, *cuts)


# ---------------------------------------------------------------- ear
@functools.lru_cache(None)
def ear():
    """왼쪽(+y) 귀: 바깥 Ø60 원판(2.4) + 둘레 벽(2.2) + 나사 기둥 2 + 안테나(8 × 8, z 517 까지). z 축 180° 돌리면 오른쪽."""
    y0, y1 = EAR_Y
    t = 2.4
    disc = cyl((0, y1 - t, ZC), "y", EAR_R, t)
    rim = cut(cyl((0, y0 - 2, ZC), "y", EAR_R, y1 - t - y0 + 2.01), cyl((0, y0 - 3, ZC), "y", EAR_R - 2.2, y1 - y0 + 3))
    posts = [cyl((x, y0 - 2, ZC), "y", 3.5, y1 - t - y0 + 2.01) for x in EAR_POSTS]
    ant = Part(extrude(Plane(origin=(0, y1 - 4.0, 470.0), z_dir=(0, 0, 1)) * RectangleRounded(8.0, 8.0, 2.0), amount=47.0).wrapped)
    e = fuse(disc, cut(rim, head_outer(0.4)), *[cut(p, head_outer()) for p in posts], ant)
    return cut(e, *holes("ear", "part:ear_L"))


PARTS = {"head_shell": head_shell, "face": face, "face_back": face_back, "ear": ear}

if __name__ == "__main__":
    only = sys.argv[1:] or list(PARTS)
    T.report({n: PARTS[n] for n in only}, PRINT_UP, SCREWS)
    print("나사 합계:", {k: sum(v[0] == k for l in SCREWS.values() for v in l) for k in ("M2.5x8", "M2x5")})
