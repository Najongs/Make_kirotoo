"""Log servo temperature, load, PWM, position, velocity and voltage to a CSV file. Read only: writes nothing to the servos.

  python tools/servo_log.py                                   # all 17 joints of joints_v24.yaml, 10 Hz, until Ctrl-C
  python tools/servo_log.py --joints R_hip_yaw,R_hip_roll,R_hip_pitch,R_knee,R_ankle_pitch,R_ankle_roll --minutes 30
  python tools/servo_log.py --hz 5 --out logs/stand_heat.csv --note "서 있기 발열, 주위 24 C"

The CSV starts with '# ' lines (config, git SHA, start time KST, note), then one row per joint per sample.
XL430 has no current sensor: load_pct is Present Load(126) in % of stall torque (+ = the robot's + direction).
Torque is never touched, so the log runs the same with torque on or off.
Do not run it while another program has the port open (the bus lock refuses it): to log while a policy runs,
call kitoru_hw.servo_log.sample() inside that loop.
"""

from __future__ import annotations

import datetime
import os
import subprocess

import _common
from kitoru_hw import servo_log

KST = datetime.timezone(datetime.timedelta(hours=9))


def git_sha() -> str:
    try:
        out = subprocess.run(["git", "-C", _common.ROBOT_DIR, "rev-parse", "--short", "HEAD"],
                             capture_output=True, text=True, timeout=5)
        dirty = subprocess.run(["git", "-C", _common.ROBOT_DIR, "status", "--porcelain", "--", "."],
                               capture_output=True, text=True, timeout=5).stdout.strip()
        return out.stdout.strip() + (" (uncommitted changes in robot/)" if dirty else "") if out.returncode == 0 else "unknown"
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def main(argv=None, clock=None, sleep=None, **robot_kwargs):
    parser = _common.parser(__doc__.splitlines()[0], default_config=_common.V24_CONFIG)
    parser.add_argument("--hz", type=float, default=10.0, help="samples per second (default 10)")
    parser.add_argument("--minutes", type=float, default=0.0, help="stop after this long (default: until Ctrl-C)")
    parser.add_argument("--out", help="CSV path (default logs/servo_<KST time>.csv under robot/)")
    parser.add_argument("--note", default="", help="free text for the header, e.g. what the robot was doing")
    parser.add_argument("--quiet", action="store_true", help="no live line per second")
    args = parser.parse_args(argv)
    if not 0 < args.hz <= 100:
        parser.error("--hz must be in (0, 100]")
    started = datetime.datetime.now(KST)
    path = args.out or os.path.join(_common.ROBOT_DIR, "logs", f"servo_{started:%Y%m%d_%H%M%S}.csv")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    kwargs = {k: v for k, v in (("clock", clock), ("sleep", sleep)) if v is not None}
    last_print = [None]

    def live(rows):
        t = rows[0]["t_s"]
        if args.quiet or (last_print[0] is not None and t - last_print[0] < 1.0):
            return
        last_print[0] = t
        hottest = max(rows, key=lambda r: r["temperature_c"])
        print(f"{t:8.1f}s  hottest {hottest['joint']} {hottest['temperature_c']} C  "
              f"battery {min(r['voltage_v'] for r in rows):.1f} V", flush=True)

    try:
        with _common.make_robot(args, **robot_kwargs) as robot:
            file, writer = servo_log.open_csv(path, [
                f"servo_log config={os.path.relpath(args.config, _common.ROBOT_DIR)} git={git_sha()}",
                f"started {started.isoformat(timespec='seconds')} hz={args.hz} minutes={args.minutes or 'until Ctrl-C'}",
                f"joints {','.join(robot.joints)}",
                f"note {args.note}"])
            try:
                print(f"logging {len(robot.joints)} joint(s) to {path} (Ctrl-C to stop)", flush=True)
                summary = servo_log.run(robot, writer, 1.0 / args.hz, args.minutes * 60, on_sample=live, **kwargs)
            finally:
                file.close()
    except (OSError, RuntimeError, ValueError) as error:  # DxlError is a RuntimeError
        parser.exit(1, f"Error: {error}\n")
    print("\n".join(summary.lines()))
    print(f"saved {path}")
    return path


if __name__ == "__main__":
    main()
