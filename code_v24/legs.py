"""키로 v24 다리 부품 — build123d. 오른다리 로컬: x · z 는 세계, y' = y + 36 (다리 축에서의 거리, 바깥 −y').
leg_link 만 자기 좌표(아래 축 A = 원점, 위 축 B = (0, 0, 95)). 치수는 out24/DESIGN_v24.md 3 · 4.1 절.
발을 뺀 부품은 y' 대칭이라 왼다리에 같은 부품을 그대로 쓴다. 발은 foot("L") 이 거울."""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build123d import Axis, Face, Plane, Polyline, Wire, extrude, make_face, revolve, Vector
from lib import (Part, CLR, PLATE_GAP, FORK_IN, FORK_OUT, GROOVE_W, ServoFrame, box, cut, cyl, fuse, prism, tear, vec)

Z_ROLL, Z_PITCH, Z_KNEE, Z_ANK = 198.45, 144.87, 49.87, -45.13
X_AROLL = -51.0
LINK = 95.0
CR_IN, CR_OUT = 14.25 + CLR, 14.25 + CLR + PLATE_GAP      # 서보 옆판(칸) 14.65 .. 18.75

S_YAW = ServoFrame((0, 0, 253), "-z", "-x")                # 몸통에 붙음, 혼 면 z 234
S_ROLL = ServoFrame((0, 0, Z_ROLL), "x", "-z")             # leg_yaw 에 붙음
S_PITCH = ServoFrame((0, 0, Z_PITCH), "-y", "-z")          # leg_roll 에 붙음
S_AROLL = ServoFrame((X_AROLL, 0, Z_ANK), "x", "z")        # leg_ankle 에 붙음
S_APITCH = ServoFrame((0, 0, Z_ANK), "-y", "z")            # 정강이 leg_link 에 붙음
L_A = ServoFrame((0, 0, 0), "-y", "z")                     # leg_link 칸 서보(허벅지 = 무릎, 정강이 = 발목 피치)
L_B = ServoFrame((0, 0, LINK), "-y", "-z")                 # leg_link 포크 축(혼 나사 자리만 씀 — 네 방향 대칭)

PRINT_UP = {"leg_yaw": (0, 0, -1), "leg_roll": (0, 1, 0), "leg_link": (0, 0, 1), "leg_ankle": (1, 0, 0),
            "foot_R": (0, 0, 1), "foot_L": (0, 0, 1)}

# 발판 윤곽(v3, 오른발 출력 좌표 px, py) -> 세계 x = px − 7, y' = py − 14
SOLE_PX = [(48, -35), (-49, -35), (-55.8, -33.7), (-60, -31.2), (-63.2, -28), (-65.7, -23.8), (-67, -20.2), (-67, 13.6),
           (-66.5, 16), (-65.1, 17.9), (-63.1, 19.2), (-20.6, 34.6), (-18.6, 35), (33.2, 35), (63.1, 24.3), (65.9, 22.2),
           (67, 18.7), (67, -17), (66.5, -21.3), (63.9, -27.1), (60, -31.2), (53.8, -34.3)]
SOLE = [(px - 7.0, py - 14.0) for px, py in SOLE_PX]
FLOOR_Z0, FLOOR_Z1 = -74.13, -69.13
# 고무 패드 Ø12 × 6 (v3 자리, 오른발 (x, y')) — 바닥 z −80.13..−74.13 에 붙임, 출력하지 않음
FOOT_PADS = [(-55.5, -43.0), (-62.0, -0.37), (41.5, -43.0), (48.0, 4.73), (0.0, 13.0)]


def _arc(cx, cz, r, a0, a1, n=24):
    return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)), cz + r * math.sin(math.radians(a0 + (a1 - a0) * i / n)))
            for i in range(n + 1)]


def _mirror_y(pts):
    return [(u, -v) for u, v in pts]


def _sym_window(F, sx, up, ys=(-19.0, -8.5), half=7.0):
    """y' 대칭 케이블 창(leg_roll 처럼 zs 가 출력 위아래일 때): ys 곧은 부분 + zs 양끝 45° 뾰족."""
    a = F.w(sx * 14.0, 0, 0); n = F.xs * sx
    y0, y1 = ys; k = (y1 - y0) / 2; ym = (y0 + y1) / 2
    loc = [(y0, -half), (ym, -half - k), (y1, -half), (y1, half), (ym, half + k), (y0, half)]
    pts = [a + F.ys * y + F.zs * z for y, z in loc]
    f = Face(Wire.make_polygon(pts, close=True))
    return Part(extrude(f, amount=CLR + PLATE_GAP + 1.0, dir=n).wrapped)


# ------------------------------------------------------------------ leg_yaw
YAW_X = 16.5          # 덩어리 반폭: 롤 포크 안쪽 면 |x| 19 에서 2.5 (롤 ±34° 내내 포크 끝은 |x| 19 밖)
YAW_TOP = S_ROLL.w(0, 11.25, 0).Z + CLR       # 210.1 롤 서보 위 0.4


def leg_yaw():
    # 허브 r 12.1 (z 225.9..234) · 베어링 안쪽 테 받침 r 14.5 (222.5..225.9) · 45° 원뿔, 가운데 Ø9.
    # 받침 윗면: 안쪽 0.4(베어링 모서리 모따기 안) · 바깥 1.0 을 45° 로 모따 평평한 턱을 1.0 으로(허브를 판에 놓을 때 한쪽 턱 ≤ 1)
    prof = [(4.5, 234.0), (12.1, 234.0), (12.1, 226.3), (12.5, 225.9), (13.5, 225.9), (14.5, 224.9), (14.5, 222.5),
            (14.5 + 222.5 - YAW_TOP, YAW_TOP), (4.5, YAW_TOP)]
    f = Face(Wire.make_polygon([Vector(r, 0, z) for r, z in prof], close=True))
    rev = revolve(f, Axis.Z)
    body = rev & box(-YAW_X, YAW_X, -CR_OUT, CR_OUT, YAW_TOP - 1, 240)
    plates = [box(-YAW_X, YAW_X, s * CR_IN, s * CR_OUT, 166.5, YAW_TOP + 1.0) for s in (1, -1)]
    p = fuse(body, *plates)
    up = (0, 0, -1)
    holes = [cyl((0, 0, YAW_TOP - 1), "z", 10.5, 225.9 - YAW_TOP + 1)]                # 속 비움(드라이버 길 겸)
    holes += S_YAW.horn_holes(1, t=5.5, extra=4.0)                                     # 혼 나사 4, 아래에서
    for sx in (1, -1):
        holes += S_ROLL.side_holes(sx, up=up)
        holes.append(S_ROLL.cable_window(sx, up))
    return cut(p, *holes)


# ------------------------------------------------------------------ leg_roll
def leg_roll():
    # xz 단면을 y' ±17 로 밀어낸 H 꼴. 포크 안쪽 뿌리를 x 17.4..19 로 두껍게(롤 서보 몸 |x| 17 에서 0.4)
    half = [(CR_IN, Z_PITCH + 11.65), (CR_IN, 110.9), (CR_OUT, 110.9), (CR_OUT, 144.25), (FORK_OUT, 150.0),
            (FORK_OUT, Z_ROLL + 13.0), (FORK_IN, Z_ROLL + 13.0), (FORK_IN, 171.6), (17.4, 170.0), (17.4, Z_ROLL - 38.8)]
    P = half + [(-x, z) for x, z in reversed(half)]
    p = prism(P, "y", -17.0, 17.0)
    # 피치 축에서 r 38.4 밖의 칸 끝 귀퉁이를 깎음(허벅지 상자 윗면이 축에서 38.8)
    ring = box(-30, 30, -20, 20, 100, Z_PITCH) - cyl((0, -20, Z_PITCH), "y", 38.4, 40)
    # 포크 판 위 귀퉁이 45° (y'z): |y'| + (z − 축) > 18.4 를 깎음
    corners = [prism([(s * 18.0, Z_ROLL + 0.4), (s * 18.0, Z_ROLL + 14.0), (s * 4.4, Z_ROLL + 14.0)], "x", -30, 30) for s in (1, -1)]
    up = (0, 1, 0)
    holes = [ring, *corners]
    # 무게(힘이 덜 가는 곳만): 포크 판 육각 창(x 관통, y'z 에서 45°, 혼 아래 나사 자리에서 5 · 가운데 판에서 3.4 떨어짐),
    # 칸 판 아래 귀퉁이 45° (나사 y' ±6 둘레 살 8 남김), 가운데 판 마름모 구멍(z 관통)
    for sx in (1, -1):
        holes.append(prism([(0, 163.0), (11.0, 174.0), (11.0, 175.0), (0, 186.0), (-11.0, 175.0), (-11.0, 174.0)], "x", sx * 16.0, sx * 26.0))
    for s in (1, -1):
        holes.append(prism([(s * 10.0, 109.0), (s * 18.0, 109.0), (s * 18.0, 117.9)], "x", -30, 30))
    holes.append(prism([(-7.0, 0.0), (0.0, -7.0), (7.0, 0.0), (0.0, 7.0)], "z", 150.0, 165.0))
    for side in (1, -1):
        holes += S_ROLL.horn_holes(side, skip="+z", up=up)
        holes.append(S_ROLL.groove(side, "+z", 14.0))
    for sx in (1, -1):
        holes += S_PITCH.side_holes(sx, up=up)
        holes.append(_sym_window(S_PITCH, sx, up))
    return cut(p, *holes)


# ------------------------------------------------------------------ leg_link
BOX0, BOX1 = 35.25 + CLR, LINK - 38.8                # 35.65 .. 56.2
C29, S29 = math.cos(math.radians(29.6)), math.sin(math.radians(29.6))


def _rear_cut():
    """발목 피치 뒤로 29.6° 에서 발목 롤 서보(앞면 x −34) 가 들어오는 자리: 발목 좌표 x ≥ −33.2 (h 35..48),
    그 위는 45° 지붕 h = 37.5 − x 로 닫아 서포트 없이."""
    xa = lambda h: -(33.2 - S29 * h) / C29
    x0 = (-33.2 + S29 * 37.5) / (C29 + S29); h0 = 37.5 - x0
    return prism([(x0, h0), (xa(28.0), 28.0), (-45.0, 28.0), (-45.0, 37.5 + 45.0)], "y", -30, 30)


def leg_link():
    A, B = L_A, L_B
    cr = [box(s * CR_IN, s * CR_OUT, -17, 17, -4.0, BOX0 + 1.0) for s in (1, -1)]
    bx = box(-CR_OUT, CR_OUT, -FORK_OUT, FORK_OUT, BOX0, BOX1)
    # 포크 판: xz 윤곽(밑은 상자 폭 18.75 에서 45° 로 반폭 14, 위는 B 둘레 r 14)
    ol = [(-CR_OUT, BOX1 - 1.0), (CR_OUT, BOX1 - 1.0), (CR_OUT, BOX1), (14.0, BOX1 + CR_OUT - 14.0)] + _arc(0, LINK, 14.0, 0, 180) + \
         [(-14.0, BOX1 + CR_OUT - 14.0), (-CR_OUT, BOX1)]
    forks = [prism(ol, "y", s * FORK_IN, s * FORK_OUT) for s in (1, -1)]
    # 포크 뿌리 바깥 45° 살 3 mm (상자 옆면 ~ 포크 바깥 면)
    ribs = [prism([(s * (FORK_OUT - 0.5), BOX1 - 3.5), (s * (FORK_OUT + 3.0), BOX1), (s * (FORK_OUT - 0.5), BOX1 + 3.5)], "x", -14, 14)
            for s in (1, -1)]
    p = fuse(bx, *cr, *forks, *ribs)
    # 상자 밑: 칸 사이 45° 박공(꼭대기 폭 8) + 칸 밖(|y'| > 17) 45° 모따기
    gable = prism([(-CR_IN, BOX0 - 1), (-CR_IN, BOX0), (-4.0, BOX0 + CR_IN - 4.0), (4.0, BOX0 + CR_IN - 4.0), (CR_IN, BOX0), (CR_IN, BOX0 - 1)],
                  "y", -30, 30)
    ch = [prism([(s * 17.0, BOX0 - 1), (s * 17.0, BOX0), (s * 26.0, BOX0 + 9.0), (s * 26.0, BOX0 - 1)], "x", -30, 30) for s in (1, -1)]
    up = (0, 0, 1)
    holes = [gable, *ch, _rear_cut()]
    holes += [tear((-30, s * 9.0, 51.5), "x", 2.0, 60, up) for s in (1, -1)]       # 케이블 타이
    for sx in (1, -1):
        holes += A.side_holes(sx, up=up)
        holes.append(A.cable_window(sx, up))
    for side in (1, -1):
        holes += B.horn_holes(side, skip="+z", up=up)
        holes.append(B.groove(side, "+z", 15.0))
    return cut(p, *holes)


# ------------------------------------------------------------------ leg_ankle
ANK_TOP0 = Z_ANK + 35.25 + CLR      # −9.48 롤 서보 위 0.4
ANK_TOP1 = -4.5


def leg_ankle():
    R, P = S_AROLL, S_APITCH
    z = lambda rel: Z_ANK + rel
    parts = [box(-68.0, -46.0, -CR_OUT, CR_OUT, ANK_TOP0, ANK_TOP1)]
    for s in (1, -1):
        parts.append(box(-68.0, -42.0, s * CR_IN, s * CR_OUT, z(-12.0), ANK_TOP0 + 0.5))     # 칸 옆판
        parts.append(box(-68.0, -46.0, s * CR_IN, s * CR_OUT, ANK_TOP0, ANK_TOP1))
        parts.append(box(-42.5, -35.0, s * CR_IN, s * CR_OUT, z(14.0) - 0.5, z(35.25)))       # 칸 앞 윗부분 x ≤ −35
        # 칸 -> 포크 45° (안쪽 면 14.65 -> 19, 바깥 면 18.75 -> 24.5, 두께 4.1 유지), z 축 −4..+14
        tr = [(-42.5, CR_IN), (-40.3, CR_IN), (-35.95, FORK_IN), (-30.0, FORK_IN), (-30.0, FORK_OUT), (-36.25, FORK_OUT), (-42.0, CR_OUT),
              (-42.5, CR_OUT)]
        parts.append(prism([(x, s * y) for x, y in tr], "z", z(-4.0), z(19.0)))
        # 윗면 축+19 (x ≤ −10, 앞은 45°): 층 사이 굽힘 단면계수를 v3(809 mm³)보다 크게
        # 포크 판: 앞은 피치 축 둘레 r 14, 위 z 축+14, 밑은 축−14 에서 x −14 부터 45° 로 축−4 까지 올라감(발 혼 판이 롤로 돌 자리)
        ol = [(-36.25, z(19.0)), (-36.25, z(-4.0)), (-24.0, z(-4.0)), (-14.0, z(-14.0))] + _arc(0, Z_ANK, 14.0, -90, 90) + [(-5.0, z(14.0)), (-10.0, z(19.0))]
        parts.append(prism(ol, "y", s * FORK_IN, s * FORK_OUT))
    p = fuse(*parts)
    up = (1, 0, 0)
    # 뒤 위 모서리 45° 4.5: 무릎을 117° 넘게 굽힐 때 고관절 피치 칸에 닿던 자리
    holes = [prism([(-69.0, ANK_TOP1 + 1.0), (-69.0, ANK_TOP1 - 5.5), (-62.5, ANK_TOP1 + 1.0)], "y", -30, 30)]
    for sx in (1, -1):
        holes += R.side_holes(sx, up=up)
        holes.append(R.cable_window(sx, up))
    for side in (1, -1):
        holes += P.horn_holes(side, skip="+x", up=up)
        holes.append(P.groove(side, "+x", 15.0))
    return cut(p, *holes)


# ------------------------------------------------------------------ foot
FOOT_HW = 13.5        # 혼 · 아이들러 판 반폭(축 높이). 명세 12 -> 13.5: 혼 나사 카운터보어(r 2.4, y' ±8) 둘레 살 1.6 -> 3.1
FOOT_TOP = Z_ANK + 4.5


def _foot_R():
    R = S_AROLL
    floor = prism(SOLE, "z", FLOOR_Z0, FLOOR_Z1)
    # 판: y'z 윤곽 — 반폭 13.5 로 축−16 까지, 그 아래 45° 로 벌어져 바닥판에 닿음
    zw = Z_ANK - 16.0
    yz = [(-FOOT_HW, FOOT_TOP), (FOOT_HW, FOOT_TOP), (FOOT_HW, zw), (FOOT_HW + zw - FLOOR_Z1, FLOOR_Z1), (FOOT_HW + zw - FLOOR_Z1, FLOOR_Z0),
          (-(FOOT_HW + zw - FLOOR_Z1), FLOOR_Z0), (-(FOOT_HW + zw - FLOOR_Z1), FLOOR_Z1), (-FOOT_HW, zw)]
    xh0, xh1 = X_AROLL + FORK_IN, X_AROLL + FORK_OUT          # −32 .. −26.5
    xi0, xi1 = X_AROLL - FORK_OUT, X_AROLL - FORK_IN          # −75.5 .. −70
    plates = [prism(yz, "x", xh0, xh1), prism(yz, "x", xi0, xi1)]
    # 축 − 20 아래는 앞뒤로 45° 두껍게(판 ↔ 바닥판 살 4 mm). 아이들러 판 뒤는 바닥판 밖이라 앞으로만
    zf = Z_ANK - 20.0; hw = FOOT_HW + 4.0
    fl = [prism([(xh0 - 4.0, FLOOR_Z1 - 0.5), (xh1 + 4.0, FLOOR_Z1 - 0.5), (xh1 + 4.0, FLOOR_Z1), (xh1, zf), (xh0, zf), (xh0 - 4.0, FLOOR_Z1)],
                "y", -hw, hw),
          prism([(xi0, FLOOR_Z1 - 0.5), (xi1 + 4.0, FLOOR_Z1 - 0.5), (xi1 + 4.0, FLOOR_Z1), (xi1, zf), (xi0, zf)], "y", -hw, hw)]
    # 바닥판 밖으로 나간 판 · 살은 바닥판 윤곽에서 45° 로 벌어지는 테 안만 남김(서포트 없이)
    env = extrude(Face(Wire.make_polygon([Vector(x, y, FLOOR_Z1) for x, y in SOLE], close=True)), amount=40.0, dir=(0, 0, 1), taper=-45)
    up = fuse(*plates, *fl) & (env + prism(SOLE, "z", FLOOR_Z0 - 1, FLOOR_Z1 + 0.01))
    p = fuse(floor, up)
    holes = []
    for side in (1, -1):
        holes += R.horn_holes(side, skip="+z", up=(0, 0, 1))
        holes.append(R.groove(side, "+z", 6.0))
    return cut(p, *holes)


def foot(side="R"):
    f = _foot_R()
    return f if side == "R" else f.mirror(Plane.XZ)


PARTS = {"leg_yaw": leg_yaw, "leg_roll": leg_roll, "leg_link": leg_link, "leg_ankle": leg_ankle,
         "foot_R": lambda: foot("R"), "foot_L": lambda: foot("L")}

# 나사: (종류, 머리 밑면 가운데 점(부품 함수 좌표), 박는 방향, 상대). 구멍과 같은 ServoFrame 값에서 만든다.
SCREWS = {
    "leg_yaw": S_YAW.horn_screws(1, "horn:hip_yaw") + S_ROLL.side_screws(1, "servo:hip_roll") + S_ROLL.side_screws(-1, "servo:hip_roll"),
    "leg_roll": S_ROLL.horn_screws(1, "horn:hip_roll", skip="+z") + S_ROLL.horn_screws(-1, "horn:hip_roll", skip="+z")
    + S_PITCH.side_screws(1, "servo:hip_pitch") + S_PITCH.side_screws(-1, "servo:hip_pitch"),
    # leg_link: 허벅지면 B = hip_pitch · A = knee, 정강이면 B = knee · A = ankle_pitch
    "leg_link": L_B.horn_screws(1, "horn:hip_pitch|knee", skip="+z") + L_B.horn_screws(-1, "horn:hip_pitch|knee", skip="+z")
    + L_A.side_screws(1, "servo:knee|ankle_pitch") + L_A.side_screws(-1, "servo:knee|ankle_pitch"),
    "leg_ankle": S_APITCH.horn_screws(1, "horn:ankle_pitch", skip="+x") + S_APITCH.horn_screws(-1, "horn:ankle_pitch", skip="+x")
    + S_AROLL.side_screws(1, "servo:ankle_roll") + S_AROLL.side_screws(-1, "servo:ankle_roll"),
    "foot_R": S_AROLL.horn_screws(1, "horn:ankle_roll", skip="+z") + S_AROLL.horn_screws(-1, "horn:ankle_roll", skip="+z"),
}
SCREWS["foot_L"] = [(k, (p[0], -p[1], p[2]), (d[0], -d[1], d[2]), m) for k, p, d, m in SCREWS["foot_R"]]


def report(parts, ups, ref=None):
    for n, fn in parts.items():
        s = fn()
        bb = s.bounding_box()
        ext = [bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z]
        u = ups[n]; ax = [abs(c) for c in u].index(1)
        dims = sorted(ext[i] for i in range(3) if i != ax) + [ext[ax]]
        r = f" (v3 {ref[n]})" if ref and n in ref else ""
        print(f"{n:10s} {s.volume / 1000:6.1f} cm3{r}  솔리드 {len(s.solids())}  valid {s.is_valid}  "
              f"bbox x {bb.min.X:.1f}..{bb.max.X:.1f} y {bb.min.Y:.1f}..{bb.max.Y:.1f} z {bb.min.Z:.1f}..{bb.max.Z:.1f}  "
              f"출력 {dims[0]:.0f}x{dims[1]:.0f}x{dims[2]:.0f} (위 {u})")


V3 = {"leg_yaw": "22.7", "leg_roll": "30.2", "leg_link": "허벅지 36.9+5.5 / 정강이 43.2+15.2", "leg_ankle": "33.4",
      "foot_R": "67.3", "foot_L": "67.3"}

if __name__ == "__main__":
    report(PARTS, PRINT_UP, V3)
