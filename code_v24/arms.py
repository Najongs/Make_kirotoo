"""키로 v24 팔 부품 — build123d. 왼팔 세계 좌표(+y 쪽). 오른팔: 두 부품 모두 z 축 둘레 180°(x 대칭). 치수는 out24/DESIGN_v24.md 3 · 4.2 절."""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import CLR, PLATE_GAP, FORK_IN, FORK_OUT, ServoFrame, box, cut, cyl, fuse, prism

Z_SH, Z_EL, YC = 306.0, 196.0, 102.0
CR_IN, CR_OUT = 14.25 + CLR, 14.25 + CLR + PLATE_GAP      # 14.65 .. 18.75
SH = ServoFrame((0, 66, Z_SH), "y", "-x")                  # 몸통 안, 혼 면 y 85
EL = ServoFrame((0, YC, Z_EL), "y", "z")                   # arm_upper 에 붙음, 혼 면 y 121
Y_IN = YC - 17.0                                           # 85 (어깨 혼 면)
Y_U1 = YC + FORK_IN - CLR                                  # 120.6: 아래팔 포크 안쪽 면 121 에서 0.4
EL_TOP0, EL_TOP1 = Z_EL + 35.25 + CLR, 236.0               # 팔꿈치 서보 위 가로판 231.65 .. 236
SIDE_TOP = 313.0                                           # 어깨 축(306) 위까지 옆판이 감싸 혼 판이 꺾이지 않게
HAND_Z0, HAND_Z1 = 86.0, Z_EL - 45.0                       # 손 z 86 .. 151
HAND_IN = 17.0                                             # 손 안쪽 면 y' −17 (포크 바깥 24.5)

PRINT_UP = {"arm_upper": (0, 1, 0), "arm_fore": (1, 0, 0)}


def _arc(cx, cz, r, a0, a1, n=24):
    return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)), cz + r * math.sin(math.radians(a0 + (a1 - a0) * i / n)))
            for i in range(n + 1)]


def _rrect(u0, u1, v0, v1, r, n=8):
    """둥근 네모 꼭짓점(u, v)."""
    return (_arc(u1 - r, v0 + r, r, -90, 0, n) + _arc(u1 - r, v1 - r, r, 0, 90, n) + _arc(u0 + r, v1 - r, r, 90, 180, n)
            + _arc(u0 + r, v0 + r, r, 180, 270, n))


def arm_upper():
    # 혼 판(y 85..90.5): x ±18.75, 위 귀퉁이 45°
    ol = [(-CR_OUT, EL_TOP0), (CR_OUT, EL_TOP0), (CR_OUT, SIDE_TOP), (CR_OUT - 7.0, SIDE_TOP + 7.0), (7.0 - CR_OUT, SIDE_TOP + 7.0),
          (-CR_OUT, SIDE_TOP)]
    horn = prism(ol, "y", Y_IN, Y_IN + 5.5)
    sides = [box(s * CR_IN, s * CR_OUT, Y_IN, Y_U1, 190.0, SIDE_TOP) for s in (1, -1)]
    top = box(-CR_OUT, CR_OUT, Y_IN, Y_U1, EL_TOP0, EL_TOP1)
    # 옆판 ↔ 혼 판 안쪽 45° 살 3 mm
    ribs = [prism([(s * CR_IN, Y_IN + 5.0), (s * (CR_IN - 3.5), Y_IN + 5.0), (s * (CR_IN - 3.0), Y_IN + 5.5), (s * CR_IN, Y_IN + 8.5)],
                  "z", EL_TOP1 - 0.5, SIDE_TOP) for s in (1, -1)]
    p = fuse(horn, *sides, top, *ribs)
    up = (0, 1, 0)
    holes = [cyl((0, Y_IN - 1, Z_SH), "y", 4.5, 8.0)]                                  # 혼 가운데 돌기 자리 Ø9
    holes += SH.horn_holes(1, up=up)
    # 무게: 옆판 마름모 창 둘(x 관통, yz 에서 45°) · 혼 판 긴 구멍(y 관통)
    for s in (1, -1):
        for zc in (252.0, 278.0):
            holes.append(prism([(YC + 1.0, zc - 12.0), (YC + 13.0, zc), (YC + 1.0, zc + 12.0), (YC - 11.0, zc)], "x", s * 12.0, s * 22.0))
    holes.append(prism(_rrect(-7.0, 7.0, 240.0, 288.0, 7.0), "y", Y_IN - 1, Y_IN + 7))
    for sx in (1, -1):
        holes += EL.side_holes(sx, up=up)
        holes.append(EL.cable_window(sx, up))
    return cut(p, *holes)


def arm_fore():
    # 포크 판: xz 윤곽 반폭 14, 위는 팔꿈치 축 둘레 r 14 에 양쪽 45° (x 를 위로 눕혀 뽑을 때 서포트 없이)
    k = 14.0 * (math.sqrt(2) - 1)
    ol = [(-14.0, HAND_Z1 - 1.0), (14.0, HAND_Z1 - 1.0), (14.0, Z_EL + k)] + _arc(0, Z_EL, 14.0, 45, 135) + [(-14.0, Z_EL + k)]
    forks = [prism(ol, "y", YC + s * FORK_IN, YC + s * FORK_OUT) for s in (1, -1)]
    # 손은 안쪽(허벅지 쪽)을 7.5 비운다: 다리를 바깥으로 벌릴 때 허벅지 어깨와 닿는 각을 늘림. 윗막대는 안쪽 포크까지 45° 로 이음
    hand = fuse(prism(_rrect(YC - HAND_IN, YC + FORK_OUT, HAND_Z0, HAND_Z1, 10.0), "x", -14.0, 14.0),
                prism([(YC - FORK_OUT, HAND_Z1), (YC, HAND_Z1), (YC, HAND_Z1 - 8.0), (YC - HAND_IN + 1.0, HAND_Z1 - 15.5),
                       (YC - HAND_IN, HAND_Z1 - 15.5), (YC - FORK_OUT, HAND_Z1 - 8.0)], "x", -14.0, 14.0))
    # 포크 ↔ 손 윗막대 안쪽 45° 살 3 mm
    ribs = [prism([(YC + s * FORK_IN, HAND_Z1 - 0.5), (YC + s * FORK_IN, HAND_Z1 + 3.0), (YC + s * (FORK_IN - 3.0), HAND_Z1),
                   (YC + s * (FORK_IN - 3.0), HAND_Z1 - 0.5)], "x", -14.0, 14.0) for s in (1, -1)]
    p = fuse(hand, *forks, *ribs)
    up = (1, 0, 0)
    holes = [prism(_rrect(YC - HAND_IN + 6.0, YC + 18.5, HAND_Z0 + 6.0, HAND_Z1 - 8.0, 6.0), "x", -20, 20)]    # 손 창(x 관통)
    for side in (1, -1):
        holes += EL.horn_holes(side, skip="+z", up=up)
        holes.append(EL.groove(side, "+z", 15.0))
    return cut(p, *holes)


PARTS = {"arm_upper": arm_upper, "arm_fore": arm_fore}

SCREWS = {
    "arm_upper": SH.horn_screws(1, "horn:shoulder") + EL.side_screws(1, "servo:elbow") + EL.side_screws(-1, "servo:elbow"),
    "arm_fore": EL.horn_screws(1, "horn:elbow", skip="+z") + EL.horn_screws(-1, "horn:elbow", skip="+z"),
}

V3 = {"arm_upper": "56+2.6", "arm_fore": "52"}

if __name__ == "__main__":
    from legs import report
    report(PARTS, PRINT_UP, V3)
