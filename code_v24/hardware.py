"""키로 v24 몸통 · 머리 전장품 겉모양 — 겹침 검사 · 그림용. 서보 17개는 model.py 가 ServoFrame 으로 따로 넣으므로 여기엔 없다.
HW = {이름: (링크, 솔리드, 질량 g)}. 질량은 v3 code_v17/mass_build20_light.json 값(6805 18 · 모터 배터리 106 · 2S 85 · OpenCR 60 ·
TTL 플러그 8 · 젯슨 140 · 팬 12 · 강압기 12 · IMU 3 · 스위치 6 · 3 · 잭 4 · 카메라 5 · 스피커 30 · 마이크 2).
자리는 out24/DESIGN_v24.md 4.3 · 4.4 와 과제 명세. [추정] 표시는 실물 치수를 재지 않은 겉모양."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import box, cyl, fuse

HIP = 36.0


def bearing(s):
    """6805: 안 25 · 밖 37 · z 226..233, 축 (0, s*36)."""
    return cyl((0, s * HIP, 226), "z", 18.5, 7) - cyl((0, s * HIP, 225), "z", 12.5, 9)


def opencr():
    """판 x −69.55..−68 · y ±37.5 · z 227.5..332.65. 부품은 뒤로 −83.5, 앞으로 −63.5 까지 — 판 가장자리 2 mm 는 비워 둠 [추정].
    아래 끝 USB 마이크로 커넥터 y −2..6 이 판 밑으로 2 나옴 [추정]."""
    return fuse(box(-69.55, -68.0, -37.5, 37.5, 227.5, 332.65),
                box(-83.5, -69.55, -35.5, 35.5, 230.0, 330.0),
                box(-68.0, -63.5, -35.5, 35.5, 230.0, 330.0),
                box(-71.5, -66.0, -2.0, 6.0, 225.5, 227.6))


def jetson():
    """젯슨 나노 2GB: 바닥판 x −51..49 · y ±40 · z 280.5..282.1, 모듈 · 방열판 · 단자 덩어리 x −38..38 · y ±33 · 위로 309.5 [추정 —
    고정 구멍 (x −44, 42; y ±29) 위는 비어 있어야 드라이버가 들어감]."""
    return fuse(box(-51, 49, -40, 40, 280.5, 282.1), box(-38, 38, -33, 33, 282.1, 309.5))


def switch(cx, cy, a, b, depth, top=324.75):
    """deck 에 세로로 꽂는 스위치 · 잭: 몸 a × b × depth (deck 윗면 아래로) + 위 테 1 mm 넓게 2 높이 [추정]."""
    return fuse(box(cx - a / 2, cx + a / 2, cy - b / 2, cy + b / 2, top - depth, top),
                box(cx - a / 2 - 1, cx + a / 2 + 1, cy - b / 2 - 1, cy + b / 2 + 1, top, top + 2))


# deck 뒤 귀퉁이 스위치 자리 (가운데 x, y, x 쪽 길이, y 쪽 길이, 깊이): 오른쪽(−y) 주전원, 왼쪽(+y) 젯슨 스위치 + DC 잭
SW_MAIN = (-73.0, -53.5, 18.4, 12.4, 18.0)
SW_JET = (-77.0, 50.5, 12.4, 8.4, 14.0)
DC_JACK = (-68.0, 63.0, 11.0, 18.0)          # 가운데 x, y, 지름, 깊이

# 머리 앞 전장품
CAM_LENS = (37.5, 453.0)                     # 렌즈 가운데 (y, z)
CAM_HOLES = [(y, z) for y in (27.0, 48.0) for z in (448.0, 460.5)]
CAM_BOARD_X = (52.6, 53.6)                   # 기판 앞면 x 53.6 = face_back 뒤면 58.6 − 기둥 5
MIC = (-37.5, 453.0)
SPK = (0.0, 431.0, 40.0, 18.0)               # 가운데 y, z, 지름, 깊이
FB_BACK = 58.6                               # face_back 뒷면 x


def camera():
    x0, x1 = CAM_BOARD_X
    return fuse(box(x0, x1, 25.0, 50.0, 446.0, 470.0),
                box(x1, x1 + 5.0, CAM_LENS[0] - 4.25, CAM_LENS[0] + 4.25, CAM_LENS[1] - 4.25, CAM_LENS[1] + 4.25),
                box(x0 - 1.5, x0, 28.0, 47.0, 464.0, 470.0))        # 뒤 케이블 단자: 구멍 줄(z 448 · 460.5)이 아래 끝에서 2 mm → 단자는 위 끝 [추정]


def mic():
    y, z = MIC
    return box(FB_BACK - 2.5, FB_BACK, y - 6.5, y + 6.5, z - 6.5, z + 6.5)


def speaker():
    y, z, d, h = SPK
    return cyl((FB_BACK, y, z), "-x", d / 2, h)


def build():
    sw = SW_MAIN
    sj = SW_JET
    dj = DC_JACK
    return {
        "bearing_6805_R": ("torso", bearing(-1), 18.0),
        "bearing_6805_L": ("torso", bearing(1), 18.0),
        "battery_motor": ("torso", box(-55, 33, -13, 13, 225.6, 260.6), 106.0),
        "battery_2s": ("torso", box(35, 50, -44, 44, 235.5, 270.5), 85.0),
        "opencr": ("torso", opencr(), 60.0),
        "opencr_ttl": ("torso", box(-89.5, -83.5, 33.0, 36.8, 275.8, 306.9), 8.0),
        "jetson": ("torso", jetson(), 140.0),
        "jetson_fan": ("torso", box(5, 45, -20, 20, 309.5, 319.5), 12.0),
        "imu": ("torso", box(-10, 10, -10, 10, 275.5, 279.5), 3.0),
        "buck": ("torso", box(-62, -52, -15, 15, 280, 305), 12.0),
        "switch_main": ("torso", switch(sw[0], sw[1], sw[2], sw[3], sw[4]), 6.0),
        "switch_jetson": ("torso", switch(sj[0], sj[1], sj[2], sj[3], sj[4]), 3.0),
        "dc_jack": ("torso", fuse(cyl((dj[0], dj[1], 324.75 - dj[3]), "z", dj[2] / 2, dj[3]),
                                  cyl((dj[0], dj[1], 324.75), "z", dj[2] / 2 + 1.5, 2.0)), 4.0),
        "camera": ("head", camera(), 5.0),
        "mic": ("head", mic(), 2.0),
        "speaker": ("head", speaker(), 33.0),             # 스피커 30 + 증폭기 3
    }


HW = build()

if __name__ == "__main__":
    for n, (ln, s, g) in HW.items():
        bb = s.bounding_box()
        print(f"{n:16s} {ln:6s} {g:6.1f} g  {s.volume / 1000:7.2f} cm3  valid {s.is_valid}  "
              f"x {bb.min.X:.1f}..{bb.max.X:.1f} y {bb.min.Y:.1f}..{bb.max.Y:.1f} z {bb.min.Z:.1f}..{bb.max.Z:.1f}")
