"""Measure command latency of one joint: Goal Position write -> the servo starts moving.

  python tools/cmd_latency.py --port /dev/kitoru_opencr --joint R_elbow
  python tools/cmd_latency.py --port /dev/kitoru_opencr --joint R_knee --trials 20 --yes   # leg lifted!

Only the chosen joint gets torque; every other servo stays limp. Arm joints can hang free;
a leg joint must be lifted off the ground (robot on a stand) so the small step moves only the leg.
Each trial: read the position, write target = position +- step (one Sync Write, as the policy does),
then poll Present Position of that servo with single READs as fast as possible until it moved more
than the threshold, then go back to the start. The latency per trial is

  t0     = perf_counter() just before the Goal Position Sync Write (includes the few us of host
           clipping in command_positions)
  t_move = perf_counter() just after the first poll whose position differs from the baseline by
           more than --threshold-deg returned

so it includes up to one poll period of quantisation, the servo's mechanical start and the
profile acceleration ramp: it is an upper bound on the pure comms delay. Return Delay Time(9) only
delays the poll answers; the Goal Position Sync Write has no answer whatever Status Return Level(68) is.
"""

from __future__ import annotations

import math
import time

import _common
from kitoru_hw.control_table import PWM_UNIT_PERCENT, TICK_RAD, VELOCITY_UNIT_RAD_S

MAX_STEP_DEG = 5.0             # same cap as range_check
MAX_PWM = 885                  # PWM Limit(36) factory value
MAX_PROFILE_VELOCITY = 230     # README 8: the policy runs at 230 (5.5 rad/s) after the held test
ACCEL_UNIT_RAD_S2 = 214.577 * math.tau / 3600   # Profile Acceleration(108), 214.577 rev/min^2
DEFAULT_PROFILE_ACCELERATION = 5                 # Robot.arm() default, what the policy runs with today


def ramp_s(threshold_rad, profile_velocity, profile_acceleration):
    """Ideal time for the velocity profile alone to cover threshold_rad from rest (no comms, no load)."""
    v = profile_velocity * VELOCITY_UNIT_RAD_S
    a = profile_acceleration * ACCEL_UNIT_RAD_S2
    if a <= 0:
        return threshold_rad / v
    if threshold_rad <= v * v / (2 * a):
        return math.sqrt(2 * threshold_rad / a)
    return v / a + (threshold_rad - v * v / (2 * a)) / v


def wait_until(robot, name, angle, timeout, tolerance_rad):
    """Command angle and wait until the joint is there (like range_check.move_to)."""
    robot.command_positions({name: angle})
    deadline = time.monotonic() + timeout
    while True:
        position = robot.read_state([name])[name]["position_rad"]
        if abs(position - angle) <= tolerance_rad:
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.01)


def trial(robot, name, target, threshold_ticks, timeout):
    """One write + poll. Returns (latency s or None, polls, mean poll period s).

    The poll period leaves out the first gap (t0 -> first poll, which also holds the write) when there are more."""
    baseline = robot.read_register(name, "PRESENT_POSITION")
    t0 = time.perf_counter()
    robot.command_positions({name: target})
    polls, last, gaps = 0, t0, []
    while True:
        tick = robot.read_register(name, "PRESENT_POSITION")
        now = time.perf_counter()
        polls += 1
        gaps.append(now - last)
        last = now
        moved = abs(tick - baseline) > threshold_ticks
        if moved or now - t0 >= timeout:
            period = gaps[1:] or gaps
            return (now - t0 if moved else None), polls, sum(period) / len(period)


def main(argv=None, confirm=input, **robot_kwargs):
    parser = _common.parser(__doc__.splitlines()[0])
    parser.add_argument("--joint", default="R_elbow", help="joint to test (leg joints: lift the leg first)")
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--step-deg", type=float, default=3.0, help=f"step size, at most {MAX_STEP_DEG} deg")
    parser.add_argument("--threshold-deg", type=float, default=0.3, help="movement that counts as started")
    parser.add_argument("--profile-velocity", type=int, default=100, help="0.229 rev/min units (README 8 first test)")
    parser.add_argument("--profile-acceleration", type=int, default=DEFAULT_PROFILE_ACCELERATION,
                        help="214.577 rev/min^2 units, 0 = no limit (Robot.arm default 5)")
    parser.add_argument("--pwm", type=int, help="Goal PWM while testing (default: keep the servo's value)")
    parser.add_argument("--timeout", type=float, default=1.0, help="seconds to wait for movement per trial")
    parser.add_argument("--pause", type=float, default=0.3, help="seconds to rest at the start between trials")
    parser.add_argument("--yes", action="store_true", help="do not ask before moving")
    args = parser.parse_args(argv)
    args.joints = args.joint
    if args.trials < 1:
        parser.error("--trials must be at least 1")
    if not 0 < args.step_deg <= MAX_STEP_DEG:
        parser.error(f"--step-deg must be in (0, {MAX_STEP_DEG}] deg")
    if not 0 < args.threshold_deg <= args.step_deg / 2:
        parser.error("--threshold-deg must be positive and at most half of --step-deg")
    if not 1 <= args.profile_velocity <= MAX_PROFILE_VELOCITY:
        parser.error(f"--profile-velocity must be 1..{MAX_PROFILE_VELOCITY} (0 means unlimited speed)")
    if not 0 <= args.profile_acceleration <= 32767:
        parser.error("--profile-acceleration must be 0..32767")
    if args.pwm is not None and not 1 <= args.pwm <= MAX_PWM:
        parser.error(f"--pwm must be 1..{MAX_PWM}")
    if args.timeout <= 0 or args.pause < 0:
        parser.error("--timeout must be positive and --pause not negative")
    step = math.radians(args.step_deg)
    threshold = math.radians(args.threshold_deg)
    threshold_ticks = threshold / TICK_RAD
    try:
        with _common.make_robot(args, **robot_kwargs) as robot:
            name = args.joint
            delay = robot.read_register(name, "RETURN_DELAY_TIME")
            status = robot.read_register(name, "STATUS_RETURN_LEVEL")
            print(f"{name}: Return Delay Time(9) {delay} ({2 * delay} us), Status Return Level(68) {status}")
            pwm = f"{args.pwm} ({args.pwm * PWM_UNIT_PERCENT:.0f} %)" if args.pwm is not None else "servo value"
            print(f"step {args.step_deg} deg, threshold {args.threshold_deg} deg ({threshold_ticks:.1f} ticks), "
                  f"{args.trials} trials, profile velocity {args.profile_velocity} "
                  f"({args.profile_velocity * VELOCITY_UNIT_RAD_S:.2f} rad/s), profile acceleration "
                  f"{args.profile_acceleration} ({args.profile_acceleration * ACCEL_UNIT_RAD_S2:.1f} rad/s^2), Goal PWM {pwm}")
            print(f"ideal profile ramp to the threshold alone: "
                  f"{1000 * ramp_s(threshold, args.profile_velocity, args.profile_acceleration):.1f} ms")
            if not args.yes and confirm("Arm hangs free / leg lifted, hands clear? Type yes: ").strip() != "yes":
                parser.exit(1, "Cancelled\n")
            robot.arm([name], profile_velocity=args.profile_velocity,
                      profile_acceleration=args.profile_acceleration, goal_pwm=args.pwm)
            try:
                start = robot.read_state([name])[name]["position_rad"]
                limits = robot.joints[name].soft_limits_rad
                signs = [s for s in (1, -1) if limits is None or limits[0] <= start + s * step <= limits[1]]
                if not signs:
                    raise RuntimeError(f"{name}: start +- {args.step_deg} deg leaves the software limits")
                tolerance = 3 * TICK_RAD
                results = []
                for i in range(args.trials):
                    target = start + signs[i % len(signs)] * step
                    latency, polls, period = trial(robot, name, target, threshold_ticks, args.timeout)
                    results.append((latency, polls, period))
                    shown = f"{1000 * latency:7.2f} ms" if latency is not None else "   NO MOVE"
                    print(f"  trial {i + 1:2d}: target {math.degrees(target):7.2f} deg  latency {shown}  "
                          f"{polls:4d} polls, poll period {1000 * period:.2f} ms")
                    robot.hold()  # goal = where it is now (no jump if it did not move)
                    if not wait_until(robot, name, start, max(args.timeout, 2.0), tolerance):
                        raise RuntimeError(f"{name}: could not return to the start")
                    time.sleep(args.pause)
                moved = [r[0] for r in results if r[0] is not None]
                period = sum(r[2] for r in results) / len(results)
                if moved:
                    print(f"latency: mean {1000 * sum(moved) / len(moved):.2f} ms, max {1000 * max(moved):.2f} ms "
                          f"({len(moved)}/{len(results)} trials moved), poll period mean {1000 * period:.2f} ms")
                else:
                    print(f"latency: no trial moved within {args.timeout} s, poll period mean {1000 * period:.2f} ms")
                print("note: includes up to one poll period of quantisation, the servo's mechanical start and the "
                      "profile acceleration ramp above, so it is an upper bound on the pure comms delay. "
                      "The Goal Position Sync Write gets no answer whatever Status Return Level is; "
                      "Return Delay Time only slows the polls.")
            finally:
                robot.disarm()
            print("Torque off verified")
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Error: {error}\n")


if __name__ == "__main__":
    main()
