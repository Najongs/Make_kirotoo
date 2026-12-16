"""키로 v24 몸통 — pelvis · hatch · tray · chest · back_panel · deck · bushing_6805 (build123d, 세계 좌표 0 자세).
치수 정본은 out24/DESIGN_v24.md 4.3. 나사는 SPECS 한 곳에서 구멍(머리 쪽 관통 · 상대 쪽 탭)과 SCREWS 기록을 함께 만든다."""
import os, sys, math, functools
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build123d import Face, Wire, Vector, Part, Pos, extrude, loft
from lib import (CLR, PLATE_GAP, PLATE_FLUSH, M25_CLR, M25_TAP, M2_CLR, ServoFrame, box, prism, cyl, tear, fuse, cut, vec,
                 rrect, rprism)
import hardware as HWM

# ---------------------------------------------------------------- 공통
X0, X1, HY, R0 = -93.0, 70.0, 75.0, 28.0         # 겉 윤곽: 둥근 네모 x −93..70, y ±75, 모서리 r 28
HIP = 36.0
M2_TAP = 1.6                                     # M2 × 5 플라스틱 탭 밑구멍 [추정 — 드릴로 맞춤]

PRINT_UP = {"pelvis": (0, 0, 1), "hatch": (0, 1, 0), "tray": (0, 0, 1), "chest": (0, 0, 1), "back_panel": (1, 0, 0),
            "deck": (0, 0, 1), "bushing_6805": (0, 0, 1)}

YAW = {s: ServoFrame((0, s * HIP, 253), "-z", "-x") for s in (-1, 1)}            # xs = +y (둘 다)
SHO = {s: ServoFrame((0, s * 66, 306), "+y" if s > 0 else "-y", "-x") for s in (-1, 1)}   # 왼 xs=+z, 오른 xs=−z
NECK = ServoFrame((0, 0, 339), "-y", "-x")                                       # xs = −z, 혼 −y
SNAME = {-1: "R", 1: "L"}


def rrf(d, z):
    """겉 윤곽에서 d 안으로 들인 둥근 네모 면(z 높이)."""
    return Pos(0, 0, z) * rrect(X0 + d, X1 - d, -HY + d, HY - d, R0 - d)


def rr(d, z0, z1):
    return rprism(X0 + d, X1 - d, -HY + d, HY - d, R0 - d, z0, z1)


def rr_loft(d0, z0, d1, z1):
    return Part(loft([rrf(d0, z0), rrf(d1, z1)], ruled=True).wrapped)


def poly3(pts, d, length):
    """3D 평면 다각형을 방향 d 로 밀어냄."""
    return Part(extrude(Face(Wire.make_polygon([Vector(*p) for p in pts], close=True)), amount=length, dir=vec(d)).wrapped)


# 벽 자리: 이름 -> (바깥 법선, 바깥 면 좌표, 벽을 따라가는 축)
WALL = {"x+": ((1, 0, 0), X1, "y"), "x-": ((-1, 0, 0), X0, "y"), "y+": ((0, 1, 0), HY, "x"), "y-": ((0, -1, 0), -HY, "x")}


def wall_pt(side, c, inset, z):
    n, o, _ = WALL[side]
    p = o - inset * (n[0] + n[1])               # 바깥 면에서 inset 만큼 안
    return (p, c, z) if side[0] == "x" else (c, p, z)


def wall_box(side, c, in0, in1, w, z0, z1):
    """벽 안쪽 덩어리: 바깥 면에서 in0..in1 안, 벽을 따라 c ± w/2, z0..z1."""
    a, b = wall_pt(side, c - w / 2, in0, z0), wall_pt(side, c + w / 2, in1, z1)
    return box(a[0], b[0], a[1], b[1], z0, z1)


# ---------------------------------------------------------------- 나사: 구멍과 기록을 같은 값에서
SPECS = []


def screw(part, mate, kind, head, d, clr, tap=0.0, tap_d=None):
    """part = 머리가 눌러 잡는 부품, mate = 'servo:…' · 'part:…' · 'elec:…' · 'horn:…'. head = 머리 밑면 가운데(세계),
    d = 박는 방향, clr = 머리 밑부터 관통 구멍 길이, tap = 이어지는 탭 구멍 길이(상대가 출력 부품일 때)."""
    d = vec(d).normalized()
    SPECS.append(dict(part=part, mate=mate, kind=kind, head=vec(head), d=d, clr=clr, tap=tap,
                      tap_d=tap_d or (M25_TAP if kind == "M2.5x8" else M2_TAP)))


def holes(part, up=None):
    """이 부품을 지나는 관통 구멍 + 이 부품에 물리는 탭 구멍."""
    up = up or PRINT_UP.get(part)
    out = []
    for s in SPECS:
        r = (M25_CLR if s["kind"] == "M2.5x8" else M2_CLR) / 2
        if s["part"] == part and s["mate"].startswith("elec:"):         # 전장품을 눌러 잡고 이 부품에 물림
            out.append(tear(s["head"] + s["d"] * (s["clr"] - 0.6), s["d"], s["tap_d"] / 2, s["tap"] + 0.6, up))
        elif s["part"] == part:
            out.append(tear(s["head"] - s["d"] * 1.0, s["d"], r, s["clr"] + 1.0, up))
        if s["mate"] == "part:" + part and s["tap"] > 0:
            out.append(tear(s["head"] + s["d"] * (s["clr"] - 0.6), s["d"], s["tap_d"] / 2, s["tap"] + 0.6, up))
    return out


def screws_dict(specs):
    out = {}
    for s in specs:
        h, d = s["head"], s["d"]
        out.setdefault(s["part"], []).append((s["kind"], (round(h.X, 3), round(h.Y, 3), round(h.Z, 3)),
                                              (round(d.X, 4), round(d.Y, 4), round(d.Z, 4)), s["mate"]))
    return out


def servo_side(part, mate, sf, sx, gap, t, rows=(-28, -4)):
    """서보 옆면 sx(±1) 나사 4개: 머리는 판 바깥 면 w(sx·(14.25+gap+t)), 방향 −xs·sx."""
    for y in rows:
        for z in (-6, 6):
            screw(part, mate, "M2.5x8", sf.w(sx * (14.25 + gap + t), y, z), sf.xs * (-sx), gap + t + 0.5)


def servo_end(part, mate, sf, gap, t):
    """케이블 끝면(ys = −35.25) 나사 4개."""
    for x in (-8, 8):
        for z in (-6, 6):
            screw(part, mate, "M2.5x8", sf.w(x, -35.25 - gap - t, z), sf.ys, gap + t + 0.5)


# ---- 나사 목록 (조립 순서대로)
# ① 요 서보 → pelvis 바깥 벽(0.4 띄운 판 4.1), 한쪽 4. 요 서보 xs = +y 라 바깥 면은 왼쪽 sx=+1, 오른쪽 sx=−1
for s in (-1, 1):
    servo_side("pelvis", f"servo:{SNAME[s]}_hip_yaw", YAW[s], s, CLR, PLATE_GAP)
# ② hatch → pelvis 앞뒤 받침 하나씩(아래에서). 문은 x −11 기준 앞뒤 대칭
HATCH_SCREWS = [(36.2, 0.0), (-58.2, 0.0)]
for x, y in HATCH_SCREWS:
    screw("hatch", "part:pelvis", "M2.5x8", (x, y, 223.5), (0, 0, 1), 3.2, 6.0)     # 쐐기 2.6 + 틈 0.6 → 물림 4.8
# ③ tray → pelvis 기둥 4(위에서, 머리 자리 0.5 파서 물림 4.5)
TRAY_POSTS = [(-39.2, -53.5), (-39.2, 53.5), (15.2, -53.5), (15.2, 53.5)]
for x, y in TRAY_POSTS:
    screw("tray", "part:pelvis", "M2.5x8", (x, y, 275.0), (0, 0, -1), 3.5 + 0.5, 6.0)
# ③ 젯슨 → tray 기둥 4 (기판 윗면에서)
JET_HOLES = [(x, y) for x in (-44.0, 42.0) for y in (-29.0, 29.0)]
for x, y in JET_HOLES:
    screw("tray", "elec:jetson", "M2.5x8", (x, y, 282.1), (0, 0, -1), 1.6, 7.0)
# ④ chest 아래 턱 ← pelvis 벽을 지나 옆 나사 6 (z 266)
LIP_SCREWS = [("x+", -28.0), ("x+", 28.0), ("y+", 25.0), ("y-", 25.0), ("x-", -44.0), ("x-", 44.0)]   # 뒤 ±44: TTL 플러그(y 33..36.8) 홈을 비킴
LIP_Z = 266.0
for side, c in LIP_SCREWS:
    n = WALL[side][0]
    screw("pelvis", "part:chest", "M2.5x8", wall_pt(side, c, 0.0, LIP_Z), (-n[0], -n[1], 0), 3.0 + CLR + 0.5, 5.0)
# ⑤ 어깨 서보 → deck(위에서, 바로 닿는 판 4.5). 왼 xs=+z → 윗면 sx=+1, 오른 xs=−z → sx=−1
for s in (-1, 1):
    servo_side("deck", f"servo:{SNAME[s]}_arm_swing", SHO[s], s, 0.0, PLATE_FLUSH)
# ⑤ 목 서보 → deck: 밑에서 4 (xs=−z → 아랫면 sx=+1) + 뒤 끝 벽 4
servo_side("deck", "servo:head_nod", NECK, 1, 0.0, PLATE_FLUSH)
servo_end("deck", "servo:head_nod", NECK, CLR, PLATE_GAP)
# ⑤ deck 블록 ← chest 벽 바깥에서 6 (z 328.5)
DECK_BLOCKS = [("x+", -28.0), ("x+", 28.0), ("y+", 40.0), ("y-", 40.0), ("y+", -52.0), ("y-", -52.0)]
BLOCK_Z = 328.5
for side, c in DECK_BLOCKS:
    n = WALL[side][0]
    screw("chest", "part:deck", "M2.5x8", wall_pt(side, c, 0.0, BLOCK_Z), (-n[0], -n[1], 0), 2.6 + CLR + 0.5, 5.0)
# ⑦ back_panel → chest 리브 4 (판 3 + 틈 0.4 → 물림 4.6)
PANEL_SCREWS = [(y, z) for y in (-36.5, 36.5) for z in (312.5, 329.0)]   # 판 끝까지 살 3.5, 덧살 꼭지가 TTL(z ≤ 306.9) 위 0.6
for y, z in PANEL_SCREWS:
    screw("back_panel", "part:chest", "M2.5x8", (X0, y, z), (1, 0, 0), 3.0 + CLR + 0.5, 5.0)

SCREWS = screws_dict(SPECS)


# ---------------------------------------------------------------- pelvis
PZ0, PZ1, FLOOR_TOP = 223.5, 270.0, 227.0
BOX_X0, BOX_X1 = -39.75, 15.75                   # 요 서보 칸 앞뒤 벽 바깥 끝(서보 x −35.25..11.25 + 0.4 + 4.1)


def driver_window(side_y, xc, z0=241.0, z1=263.0):
    """겉벽의 드라이버 창: 폭 8, 위가 45° 로 뾰족."""
    return prism([(xc - 4, z0), (xc + 4, z0), (xc + 4, z1), (xc, z1 + 4), (xc - 4, z1)], "y",
                 side_y * (HY - 4.0), side_y * (HY + 1.0))


@functools.lru_cache(None)
def pelvis():
    body = cut(rr(0, PZ0, PZ1), rr(3.0, FLOOR_TOP, PZ1 + 1))
    body = cut(body, rr_loft(3.0, PZ1 - 1.0, 2.0, PZ1 + 0.01))                # 위 끝 안쪽 45° 모따기
    add = []
    for s in (-1, 1):
        yc = s * HIP
        add.append(cyl((0, yc, PZ0), "z", 22.6, 236.0 - PZ0))                  # 베어링 둘레 고리(벽 4), 요 서보가 앉음
        add.append(box(BOX_X0, BOX_X1, s * 17.25, s * 21.35, FLOOR_TOP - 0.5, 266))   # 배터리 칸 벽 = 서보 안쪽 벽
        add.append(box(BOX_X0, BOX_X1, s * 50.65, s * 54.75, FLOOR_TOP - 0.5, 266))   # 서보 바깥 벽(나사 4)
        for x0, x1 in ((BOX_X0, -35.65), (11.65, BOX_X1)):                    # 앞뒤 가로 벽: 겉벽까지 상자로, 윗면 261
            add.append(box(x0, x1, s * 17.25, s * 72.5, FLOOR_TOP - 0.5, 261))
        for x, y in TRAY_POSTS:                                                # tray 받침 기둥 Ø7, 윗면 271.5
            if y * s > 0:
                add.append(cyl((x, y, FLOOR_TOP - 0.5), "z", 3.5, 271.5 - FLOOR_TOP + 0.5))
        add.append(box(-73.0, -64.6, s * 36.0, s * 41.5, FLOOR_TOP - 0.5, 234.0))     # OpenCR 아래 홈 기둥
        for xc in (-30.0, 0.0):                                                # 모터 배터리 위 멈춤 턱(밑 45°, 평평한 끝 1)
            add.append(prism([(s * 12.4, 261.0), (s * 13.4, 261.0), (s * 17.4, 257.0), (s * 17.4, 264.0), (s * 12.4, 264.0)],
                             "x", xc - 4, xc + 4))
        # 2S 배터리 받침 리브 · 옆벽 · 뒤 멈춤
        for y0, y1 in ((20.0, 22.4), (41.6, 44.0)):
            add.append(box(34.6, 50.4, s * y0, s * y1, FLOOR_TOP - 0.5, 235.1))
        add.append(box(32.2, 53.0, s * 44.4, s * 46.8, FLOOR_TOP - 0.5, 255.0))
        add.append(box(32.2, 34.6, s * 21.35, s * 46.8, FLOOR_TOP - 0.5, 250.0))
    add.append(box(50.4, 53.0, -46.8, 46.8, FLOOR_TOP - 0.5, 262.0))           # 2S 앞 벽
    add.append(box(40.0, 50.4, -1.2, 1.2, FLOOR_TOP - 0.5, 235.1))             # 2S 가운데 리브
    add += [box(33.4, 40.0, -13.4, 13.4, 225.6, 235.1), box(-62.0, -55.4, -13.4, 13.4, 225.6, 235.1)]   # hatch 나사 받침 앞뒤(물림 6.5)
    body = fuse(body, *add)
    body = body & rr(0.0, PZ0, PZ1)                                            # 겉 윤곽 밖으로 나간 것 자름

    cuts = []
    for s in (-1, 1):
        yc = s * HIP
        cuts.append(cyl((0, yc, PZ0 - 1), "z", 16.5, 4.0))                     # 다리 허브 받침(r 14.5) 지나는 턱 구멍 r 16.5
        cuts.append(cyl((0, yc, 226.0), "z", 18.6, 233.4 - 226.0))             # 베어링 자리 r 18.6 (베어링 위 0.4)
        cuts.append(cyl((0, yc, 233.4), "z", 18.6, 236.0 - 233.4 + 0.01, 16.0 - 0.01))   # 그 위 45° 로 r 16 (혼 r 10.25 · 허브 r 12.1 지남, 벽 밑 천장 없앰)
        cuts.append(YAW[s].lbox(-14.65, 14.65, -35.65, 11.65, -17.4, 17.0))     # 서보 몸 둘레 0.4 (밑면 z 236 은 고리에 앉음)
        sx_in = 1 if s < 0 else -1                                             # 안쪽 벽 케이블 창
        cuts.append(YAW[s].cable_window(sx_in, (0, 0, 1)))
        for xc in (-28.0, -4.0):
            cuts.append(driver_window(s, xc))
        # 바닥 살 빼기(둥근 모서리 3)
        cuts.append(rprism(-35.0, 11.0, *sorted((s * 59.0, s * 71.0)), 3.0, PZ0 - 1, FLOOR_TOP + 0.1))
        cuts.append(rprism(-60.0, -44.0, *sorted((s * 18.0, s * 46.0)), 3.0, PZ0 - 1, FLOOR_TOP + 0.1))
        cuts.append(rprism(40.6, 50.0, *sorted((s * 1.8, s * 19.4)), 2.0, PZ0 - 1, FLOOR_TOP + 0.1))
        cuts.append(rprism(35.0, 50.0, *sorted((s * 23.0, s * 41.0)), 2.0, PZ0 - 1, FLOOR_TOP + 0.1))
        cuts.append(box(-69.975, -67.575, s * 35.0, s * 37.9, FLOOR_TOP - 1, 235.0))    # OpenCR 판 홈(폭 2.4)
    cuts.append(rprism(55.0, 64.5, -38.0, 38.0, 4.0, PZ0 - 1, FLOOR_TOP + 0.1))
    cuts.append(rprism(-87.0, -75.0, -30.0, 30.0, 4.0, PZ0 - 1, FLOOR_TOP + 0.1))
    cuts.append(box(-86.0, -64.0, -5.0, 9.0, PZ0 - 1, FLOOR_TOP + 0.1))        # OpenCR USB 플러그 구멍
    cuts.append(box(-55.4, 33.4, -13.4, 13.4, PZ0 - 1, 240.0))                 # 배터리 구멍(hatch)
    for m in (lambda x: x, lambda x: -22.0 - x):                               # hatch 쐐기 자리 앞뒤(천장 45°)
        cuts.append(prism([(m(33.0), PZ0 - 1), (m(40.4), PZ0 - 1), (m(39.4), PZ0), (m(33.0), PZ0 + 6.4)], "y", -13.4, 13.4))
    cuts += holes("pelvis")
    return cut(body, *cuts)


# ---------------------------------------------------------------- hatch
@functools.lru_cache(None)
def hatch():
    """배터리 문: 판 z 223.5..225.6 (모터 배터리 밑면 225.6 에 닿음), 앞뒤 끝 45° 쐐기가 자리를 잡고 나사 하나씩. 앞뒤 어느 쪽으로 넣어도 됨."""
    parts = [box(-55.4, 33.4, -13.0, 13.0, PZ0, 225.6)]
    for m in (lambda x: x, lambda x: -22.0 - x):
        w = prism([(m(33.0), PZ0), (m(39.4 - 0.57), PZ0), (m(33.0), PZ0 + 6.4 - 0.57)], "y", -13.0, 13.0)
        parts.append(cut(w, box(-55.4, 33.4, -14.0, 14.0, 225.6, 240.0)))      # 배터리 끝에서 0.4
    return cut(fuse(*parts), *holes("hatch"))


# ---------------------------------------------------------------- tray
TZ0, TZ1 = 271.5, 275.5


@functools.lru_cache(None)
def tray():
    t = rr(7.8, TZ0, TZ1) & box(-63.1, 80, -80, 80, TZ0, TZ1)               # chest 턱 안 0.4 · OpenCR 앞 0.4
    for side, c in LIP_SCREWS:                                               # chest 턱 나사 덧살(안 9.4) 피함
        t = cut(t, wall_box(side, c, -1.0, 9.8, 10.8, TZ0 - 1, TZ1 + 1))
    add = [cyl((x, y, TZ1), "z", 3.5, 5.0) for x, y in JET_HOLES]           # 젯슨 기둥 Ø7 · 높이 5 (탭 둘레 벽 2.4)
    add.append(box(-62.0, -52.0, -15.0, 15.0, TZ1, 280.0))                   # 강압기 받침(세워서 묶음)
    t = fuse(t, *add)
    cuts = [cyl((0, s * HIP, TZ0 - 1), "z", 12.0, 6.0) for s in (-1, 1)]     # 요 서보 아이들러 Ø24
    for x, y in TRAY_POSTS:                                                  # 나사 머리 자리 0.5 파냄
        cuts.append(cyl((x, y, 275.0), "z", 3.1, 2.0))
    for s in (-1, 1):
        cuts.append(rprism(-62.0, -48.0, *sorted((s * 18.0, s * 46.0)), 3.0, TZ0 - 1, TZ1 + 1))   # 케이블 길(OpenCR 쪽)
        cuts.append(rprism(-36.0, -15.0, *sorted((s * 14.0, s * 32.0)), 3.0, TZ0 - 1, TZ1 + 1))
        cuts.append(rprism(15.0, 34.0, *sorted((s * 14.0, s * 22.0)), 3.0, TZ0 - 1, TZ1 + 1))
        cuts.append(rprism(-28.0, 9.0, *sorted((s * 52.0, s * 62.0)), 3.0, TZ0 - 1, TZ1 + 1))      # 앞 나사 자리(x 15.2) 둘레 3 남김
        cuts.append(rprism(20.0, 36.0, *sorted((s * 30.0, s * 58.0)), 3.0, TZ0 - 1, TZ1 + 1))
        cuts.append(rprism(-36.0, -15.0, *sorted((s * 38.0, s * 47.0)), 3.0, TZ0 - 1, TZ1 + 1))
    cuts.append(rprism(14.0, 38.0, -10.0, 10.0, 3.0, TZ0 - 1, TZ1 + 1))
    cuts.append(rprism(48.0, 60.0, -24.0, 24.0, 3.0, TZ0 - 1, TZ1 + 1))      # 2S 배터리 전선
    cuts.append(rprism(-44.0, -14.0, -9.0, 9.0, 3.0, TZ0 - 1, TZ1 + 1))
    cuts += holes("tray")
    return cut(t, *cuts)


# ---------------------------------------------------------------- chest
CZ0, CZ1 = 262.0, 334.0
SHO_SLOT = (-35.65, 11.65, 291.2)               # 어깨 U 홈 x 범위 · 아래 끝


def corbel(side, c, top, w=10.0, depth=3.0, wall_in=2.6):
    """벽 안쪽 45° 받침 돌기: 윗면 top, 벽에서 depth 나옴."""
    n, o, _ = WALL[side]
    pts = []
    for inset, z in ((wall_in - 1.0, top), (wall_in + depth, top), (wall_in - 1.0, top - depth - 1.0)):
        pts.append(wall_pt(side, c - w / 2, inset, z))
    a = (0, 1, 0) if side[0] == "x" else (1, 0, 0)
    return poly3(pts, a, w)


@functools.lru_cache(None)
def chest():
    outer = fuse(rr(3.4, CZ0, 270.0), rr_loft(3.4, 270.0, 0.0, 273.4), rr(0.0, 273.4, CZ1))
    inner = fuse(rr(7.4, CZ0 - 1, 270.0), rr_loft(7.4, 270.0, 2.6, 274.8), rr(2.6, 274.8, CZ1 + 1))
    body = cut(outer, inner)
    add = []
    for side, c in LIP_SCREWS:                                               # 턱 나사 자리 두께 6
        add.append(wall_box(side, c, 3.4, 9.4, 10.0, CZ0, 270.0))
    for s in (-1, 1):
        add.append(prism([(s * 60.0, 291.2), (s * 73.5, 291.2), (s * 73.5, 274.7), (s * 60.0, 288.2)], "x",
                         SHO_SLOT[0], SHO_SLOT[1]))                          # 어깨 서보 밑 선반(밑 45°)
        add.append(prism([(-90.4, 272.0), (-64.0, 298.4), (-64.0, CZ1), (-90.4, CZ1)], "y", s * 38.0, s * 43.0))  # 리브
        add.append(prism([(s * 36.0, 300.0), (s * 38.5, 297.5), (s * 38.5, CZ1), (s * 36.0, CZ1)], "x", -73.0, -64.6))
        for y, z in PANEL_SCREWS:                                            # 등판 나사 자리: 밑면이 리브(|y| 38) 쪽으로 45° 내려감
            if y * s > 0:                                                    # (y 37.2 에서 z 307.3 → TTL 플러그 위 0.4)
                yi = abs(y) - 3.5
                add.append(prism([(s * yi, z + 3.5), (s * 40.0, z + 3.5), (s * 40.0, z - 1.0 - (40.0 - yi)),
                                  (s * yi, z - 1.0)], "x", -90.4, -84.5))
    for side, c in DECK_BLOCKS:                                              # deck 받침 돌기 윗면 320.2
        add.append(corbel(side, c, 320.2))
    body = fuse(body, *add) & outer
    cuts = []
    for s in (-1, 1):
        cuts.append(box(SHO_SLOT[0], SHO_SLOT[1], s * 69.0, s * 80.0, SHO_SLOT[2], CZ1 + 1))   # 어깨 U 홈(위로 열림)
        cuts.append(box(-69.975, -67.575, s * 35.0, s * 37.9, 290.0, CZ1 + 1))   # OpenCR 판 홈
    cuts.append(box(X0 - 1, -89.0, -42.0, 42.0, 274.0, CZ1 + 1))              # 등 C 창
    cuts.append(box(X0 - 1, -83.1, 32.6, 37.2, CZ0 - 1, 276.2))             # TTL 플러그 지나는 홈(chest 를 위에서 내릴 때)
    cuts += holes("chest")
    return cut(body, *cuts)


# ---------------------------------------------------------------- back_panel
@functools.lru_cache(None)
def back_panel():
    plate = box(X0, -90.0, -41.6, 41.6, 274.4, 337.0)
    top = box(X0, -63.4, -41.6, 41.6, CZ1, 337.0)
    p = fuse(plate, top)
    cuts = [box(X0 - 1, -89.0, y - 1.5, y + 1.5, 281.0, 300.0) for y in (-24.0, -16.0, -8.0, 0.0, 8.0, 16.0, 24.0)]
    cuts += [box(-84.0 + 8 * i, -79.0 + 8 * i, -30.0, 30.0, CZ1 - 1, 338) for i in range(2)]  # 윗판 환기 홈
    cuts += holes("back_panel")
    return cut(p, *cuts)


# ---------------------------------------------------------------- deck
DZ0, DZ1 = 320.25, 324.75


@functools.lru_cache(None)
def deck():
    plate = rr(3.0, DZ0, DZ1) & fuse(box(-62.0, 80, -80, 80, DZ0, DZ1),
                                     box(-88.0, -61.0, 44.5, 80, DZ0, DZ1), box(-88.0, -61.0, -80, -44.5, DZ0, DZ1))
    add = [plate]
    for s in (-1, 1):
        add.append(box(-35.25, 11.25, s * 60.0, s * 82.0, DZ0, DZ1))          # 어깨 자리: U 홈을 지나 |y| 82
        add.append(prism([(-39.75, DZ1), (-39.75, 343.0), (-58.0, DZ1)], "y", s * 12.0, s * 17.0))   # 뒤 벽 버팀
        add.append(prism([(15.75, DZ1), (15.75, 336.0), (27.0, DZ1)], "y", s * 12.0, s * 17.0))      # 앞 벽 버팀
    add.append(box(-39.75, -35.65, -17.0, 17.0, DZ1, 351.5))                  # 목 서보 뒤 끝 벽(나사 4, z 347 구멍 위 살 2.9)
    add.append(box(11.65, 15.75, -17.0, 17.0, DZ1, 340.0))                    # 앞 받침 벽(나사 없음)
    for side, c in DECK_BLOCKS:                                               # chest 옆 나사 블록(z 332.25 까지, 두께 8)
        add.append(wall_box(side, c, 3.0, 11.0, 10.0, DZ1 - 0.5, 332.25))
    d = fuse(*add)
    sw, sj, dj = HWM.SW_MAIN, HWM.SW_JET, HWM.DC_JACK
    cuts = [box(sw[0] - sw[2] / 2 - 0.4, sw[0] + sw[2] / 2 + 0.4, sw[1] - sw[3] / 2 - 0.4, sw[1] + sw[3] / 2 + 0.4, DZ0 - 1, DZ1 + 1),
            box(sj[0] - sj[2] / 2 - 0.4, sj[0] + sj[2] / 2 + 0.4, sj[1] - sj[3] / 2 - 0.4, sj[1] + sj[3] / 2 + 0.4, DZ0 - 1, DZ1 + 1),
            cyl((dj[0], dj[1], DZ0 - 1), "z", dj[2] / 2 + 0.2, 7.0),
            rprism(-58.0, -44.0, -10.0, 10.0, 2.0, DZ0 - 1, DZ1 + 1)]          # 카메라 납작 케이블(폭 20)
    for y in (-15.0, -9.0, -3.0, 3.0, 9.0, 15.0):                             # 팬 배기 홈
        cuts.append(rprism(28.0, 44.0, y - 1.5, y + 1.5, 1.4, DZ0 - 1, DZ1 + 1))
    for y in (-8.0, -2.0, 4.0):
        cuts.append(rprism(19.0, 26.0, y - 1.5 + 2.0, y + 1.5 + 2.0, 1.4, DZ0 - 1, DZ1 + 1))
    for s in (-1, 1):                                                         # 살 빼기
        cuts.append(rprism(-30.0, 6.0, *sorted((s * 22.0, s * 52.0)), 4.0, DZ0 - 1, DZ1 + 1))
        cuts.append(rprism(-60.0, -44.0, *sorted((s * 19.0, s * 40.0)), 3.0, DZ0 - 1, DZ1 + 1))
        cuts.append(rprism(20.0, 54.0, *sorted((s * 23.0, s * 58.0)), 4.0, DZ0 - 1, DZ1 + 1))
        cuts.append(rprism(-58.0, -36.0, *sorted((s * 45.0, s * 62.0)), 3.0, DZ0 - 1, DZ1 + 1))
    cuts.append(rprism(46.0, 58.0, -18.0, 18.0, 3.0, DZ0 - 1, DZ1 + 1))
    cuts += holes("deck")
    return cut(d, *cuts)


# ---------------------------------------------------------------- bushing
@functools.lru_cache(None)
def bushing_6805():
    """베어링이 없을 때 쓰는 부시: 안 25.2 · 밖 36.8 · 폭 7 (왼쪽 베어링 자리)."""
    return cyl((0, HIP, 226.0), "z", 18.4, 7.0) - cyl((0, HIP, 225.0), "z", 12.6, 9.0)


PARTS = {"pelvis": pelvis, "hatch": hatch, "tray": tray, "chest": chest, "back_panel": back_panel, "deck": deck,
         "bushing_6805": bushing_6805}


def report(parts, print_up, screws):
    import numpy as np
    for n, fn in parts.items():
        s = fn()
        bb = s.bounding_box()
        u = np.array(print_up[n], float)
        ext = np.array([bb.size.X, bb.size.Y, bb.size.Z])
        h = float(ext[np.argmax(np.abs(u))])
        foot = sorted(ext[np.abs(u) < 0.5].tolist())
        nsol = len(s.solids())
        k = {"M2.5x8": 0, "M2x5": 0}
        for v in screws.get(n, []):
            k[v[0]] += 1
        fits = h <= 220 and foot[1] <= 220
        print(f"{n:13s} {s.volume / 1000:7.1f} cm3  solids {nsol}  valid {s.is_valid}  "
              f"bbox x {bb.min.X:.1f}..{bb.max.X:.1f} y {bb.min.Y:.1f}..{bb.max.Y:.1f} z {bb.min.Z:.1f}..{bb.max.Z:.1f}  "
              f"출력 {foot[0]:.0f}×{foot[1]:.0f}×높이 {h:.0f} {'들어감' if fits else '넘침'}  나사(머리 쪽) M2.5x8 {k['M2.5x8']} M2x5 {k['M2x5']}")


if __name__ == "__main__":
    only = sys.argv[1:] or list(PARTS)
    report({n: PARTS[n] for n in only}, PRINT_UP, SCREWS)
    print("나사 합계:", {k: sum(v[0] == k for l in SCREWS.values() for v in l) for k in ("M2.5x8", "M2x5")})
