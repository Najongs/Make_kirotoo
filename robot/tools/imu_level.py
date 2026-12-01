"""Level-zero the OpenCR IMU: hold the torso level and still, measure gravity, save imu.r_level. Torque is never touched.

  python tools/imu_level.py --port /dev/kitoru_opencr                # measure ~2 s, print tilt only
  python tools/imu_level.py --port /dev/kitoru_opencr --save         # also write imu.r_level into the YAML
  python tools/imu_level.py --port /dev/kitoru_opencr --no-servos    # servo power off: IMU only

Hold the torso level (bubble level on the electronics shelf top or the pelvis plate) and keep it
still. The tool averages gravity in the body frame WITHOUT the current r_level (mount only:
r_body_board · r_board_chip), so running it again after --save gives the same r_level.
r_level is the smallest rotation that turns the measured gravity into (0, 0, -1).

  tilt <= 5 deg   fine
  5 .. 15 deg     the board mount is tilted: re-mount recommended, saving still allowed
  > 15 deg        refused (r_board_chip probably wrong, or the torso was not level)

The 5 deg rule: kitoru-rl f5c7c29 deploy/getup_t44_s1/DEPLOY.md section 9, gravity direction off by
~7 deg still 98 % get-up, ~14 deg 59-60 % [sim measured]. README 3.1절 「수평 영점 보정」.
"""

from __future__ import annotations

import datetime
import math
import time

import _common
from kitoru_hw.joints import update_imu_r_level
from kitoru_hw.opencr_imu import IDENTITY, OpenCRImu, matvec, roll_pitch_from_gravity

TARGET = (0.0, 0.0, -1.0)
WARN_DEG = 3.0   # walk policy symact s0: fixed 2.9 deg tilt -> speed error x1.08, 5 deg -> x1.22-1.28 (kitoru-rl c431abb)
REFUSE_DEG = 15.0


def fmt(v, digits=3):
    return "(" + ", ".join(f"{x:+.{digits}f}" for x in v) + ")"


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def unit(v):
    n = norm(v) or 1.0
    return [x / n for x in v]


def angle_deg(a, b):
    dot = sum(x * y for x, y in zip(unit(a), unit(b)))
    return math.degrees(math.acos(max(-1.0, min(1.0, dot))))


def level_rotation(g, target=TARGET):
    """(tilt_deg, R) with R the smallest rotation taking unit(g) onto target (Rodrigues).

    Axis = g x target, angle = acos(g . target). Callers refuse large tilts before using R, so the
    near-180 deg case (axis undefined) only returns the angle with R = None."""
    g, t = unit(g), unit(target)
    dot = max(-1.0, min(1.0, sum(x * y for x, y in zip(g, t))))
    angle = math.acos(dot)
    axis = [g[1] * t[2] - g[2] * t[1], g[2] * t[0] - g[0] * t[2], g[0] * t[1] - g[1] * t[0]]
    s = norm(axis)
    if s < 1e-12:
        return math.degrees(angle), ([row[:] for row in IDENTITY] if dot > 0 else None)
    kx, ky, kz = (c / s for c in axis)
    k = [[0.0, -kz, ky], [kz, 0.0, -kx], [-ky, kx, 0.0]]
    k2 = [[sum(k[i][m] * k[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
    sin_a, one_cos = math.sin(angle), 1.0 - math.cos(angle)
    r = [[IDENTITY[i][j] + sin_a * k[i][j] + one_cos * k2[i][j] for j in range(3)] for i in range(3)]
    return math.degrees(angle), r


def main(argv=None, **robot_kwargs):
    parser = _common.parser(__doc__.splitlines()[0])
    parser.add_argument("--save", action="store_true", help="write imu.r_level into --config")
    parser.add_argument("--seconds", type=float, default=2.0, help="how long to average")
    parser.add_argument("--hz", type=float, default=50.0, help="sample rate")
    parser.add_argument("--max-gyro", type=float, default=0.05, help="rad/s; any sample above = robot moved")
    parser.add_argument("--max-spread-deg", type=float, default=1.0, help="deg; any sample this far from the mean = moved")
    parser.add_argument("--no-servos", action="store_true", help="do not ping or read servos (servo power off)")
    args = parser.parse_args(argv)
    try:
        robot = _common.make_robot(args, **robot_kwargs)
        bus = next(iter(robot.buses.values()))
        bus.open(check_models=not args.no_servos)
        try:
            imu = OpenCRImu.from_config(bus, robot.config.imu).open()
            count = max(1, int(round(args.seconds * args.hz)))
            gravity, gyro_max = [], 0.0
            for _ in range(count):
                s = imu.read()
                # mount only, not imu.r_body_chip: the old r_level must not change the answer
                gravity.append(unit(matvec(imu.r_body_mount, s["gravity_chip"])))
                gyro_max = max(gyro_max, norm(s["gyro_chip"]))
                time.sleep(max(0.0, 1.0 / args.hz - s["read_s"]))
        finally:
            bus.close()
        mean = unit([sum(g[i] for g in gravity) / len(gravity) for i in range(3)])
        spread = max(angle_deg(g, mean) for g in gravity)
        print(f"{len(gravity)} samples: gravity (mount only) {fmt(mean)}, spread {spread:.2f} deg, "
              f"max |gyro| {gyro_max:.3f} rad/s", flush=True)
        if gyro_max > args.max_gyro or spread > args.max_spread_deg:
            parser.exit(1, f"Error: 측정 중에 몸통이 움직였습니다(|gyro| 최대 {gyro_max:.3f} rad/s > {args.max_gyro}, "
                        f"또는 퍼짐 {spread:.2f}° > {args.max_spread_deg}°). 가만히 잡고 다시 하세요. 저장 안 함\n")
        tilt, r_level = level_rotation(mean)
        roll, pitch = (math.degrees(a) for a in roll_pitch_from_gravity(mean))
        r2, p2 = round(roll, 2) + 0.0, round(pitch, 2) + 0.0     # -0.00 -> +0.00 (aarch64 Jetson printed -0.00)
        print(f"tilt {tilt:.2f} deg (roll {r2:+.2f}, pitch {p2:+.2f} deg)")
        if tilt > REFUSE_DEG:
            parser.exit(1, f"Error: 기울기 {tilt:.1f}° > {REFUSE_DEG:.0f}°. 저장을 거부합니다. 몸통이 정말 수평인지, "
                        "imu.r_board_chip 이 맞는지(README 3.1절 실물 첫 확인 ②③) 먼저 보세요\n")
        print("r_level:")
        for row in r_level:
            print(f"  - {fmt(row, 6)}")
        if tilt <= WARN_DEG:
            print(f"OK: 장착 기울기 {tilt:.1f}° ({WARN_DEG:.0f}° 이내)")
        else:
            print(f"경고: OpenCR 보드가 {tilt:.1f}° 기울어 달려 있습니다. 다시 달아 {WARN_DEG:.0f}° 안으로 맞추기를 권합니다 "
                  "(시뮬 실측: 걷기 속도 오차 2.9° ×1.08 · 5° ×1.22–1.28, 일어나기 7° 98 % · 14° 59–60 %). "
                  "r_level 로 보정은 되지만 보드를 다시 달면 이 도구를 다시 돌리세요")
        if args.save:
            note = f"imu_level.py {datetime.date.today().isoformat()} 기울기 {tilt:.1f}°"
            update_imu_r_level(args.config, r_level, note)
            print(f"saved imu.r_level to {args.config}")
    except (OSError, RuntimeError, ValueError) as error:  # DxlError is a RuntimeError
        parser.exit(1, f"Error: {error}\n")


if __name__ == "__main__":
    main()
