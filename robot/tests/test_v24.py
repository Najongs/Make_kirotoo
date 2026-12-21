"""v24 joint table, knee-by-hip curve limit, policy joint-order check, read-only servo log."""
import csv
import itertools
import json
import math

import pytest

from conftest import CONFIG_DIR, V20, calibrated, servos_for
from fake_dxl import SYNC_WRITE, WRITE, FakePort
from kitoru_hw.joints import load_config
from kitoru_hw.policy_io import PolicyIO, check_joint_order, policy_joint_order
from kitoru_hw.robot import Robot
from kitoru_hw.safety import apply_curve_limits, apply_pair_limits, clip_to_limits

import servo_log as servo_log_tool

V24 = f"{CONFIG_DIR}/joints_v24.yaml"
# kitoru-rl deploy/getup_v24_ft2_s1/obs_layout_check.json joint_order (walk_v24_* use the same order)
V24_ORDER = ["R_hip_yaw", "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle_pitch", "R_ankle_roll",
             "L_hip_yaw", "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle_pitch", "L_ankle_roll",
             "head_nod", "R_arm_swing", "R_elbow", "L_arm_swing", "L_elbow"]
# same file, ctrl_range_deg: the range the v24 policy's targets were clipped to in training
V24_CTRL_DEG = [(-14.9, 20.0), (-25.0, 2.0), (-116.1, 113.0), (0.0, 116.1), (-75.0, 30.0), (-20.0, 20.0),
                (-20.0, 14.9), (-2.0, 25.0), (-116.1, 113.0), (0.0, 116.1), (-75.0, 30.0), (-20.0, 20.0),
                (-20.0, 28.0), (-110.0, 110.0), (-130.0, 130.0), (-110.0, 110.0), (-130.0, 130.0)]
R_LEG = V24_ORDER[:6]


def enabled_curves(tmp_path):
    path = tmp_path / "joints_v24_curves_on.yaml"
    path.write_text(open(V24, encoding="utf-8").read().replace("    enabled: false\n    table_deg",
                                                               "    enabled: true\n    table_deg"), encoding="utf-8")
    config = load_config(str(path))
    assert all(c.enabled for c in config.curve_limits) and len(config.curve_limits) == 2
    return config


def test_v24_table_matches_the_v24_policy():
    config = load_config(V24)
    assert list(config.joints) == V24_ORDER
    assert len({j.motor_id for j in config.joints.values()}) == 17
    assert {j.model for j in config.joints.values()} == {"XL430-W250"}
    assert not any(j.calibrated for j in config.joints.values())
    for (name, joint), (lo, hi) in zip(config.joints.items(), V24_CTRL_DEG):
        w_lo, w_hi = (math.degrees(v) for v in joint.work_limits_rad)
        s_lo, s_hi = joint.soft_limits_rad
        assert (w_lo, w_hi) == (pytest.approx(lo, abs=1e-3), pytest.approx(hi, abs=1e-3)), name
        assert s_lo <= joint.work_limits_rad[0] and joint.work_limits_rad[1] <= s_hi, name
    head = config.joints["head_nod"]
    assert [round(math.degrees(v), 2) for v in head.soft_limits_rad] == [-25.5, 34.5]  # v24 first contact 27 / 36 - 1.5


def test_v24_keeps_the_v20_table_and_only_changes_the_head():
    v20, v24 = load_config(V20).joints, load_config(V24).joints
    assert "nod_crank" in v20 and "nod_crank" not in v24
    for name in V24_ORDER:
        if name != "head_nod":
            assert (v20[name].motor_id, v20[name].soft_limits_rad, v20[name].work_limits_rad) == \
                   (v24[name].motor_id, v24[name].soft_limits_rad, v24[name].work_limits_rad), name
    assert v24["head_nod"].motor_id == v20["nod_crank"].motor_id


def test_curve_limits_ship_disabled():
    config = load_config(V24)
    assert [(c.name, c.x, c.y, c.enabled) for c in config.curve_limits] == [
        ("R_knee_by_hip_pitch", "R_hip_pitch", "R_knee", False), ("L_knee_by_hip_pitch", "L_hip_pitch", "L_knee", False)]
    targets = {"R_hip_pitch": math.radians(89), "R_knee": math.radians(60)}
    assert apply_curve_limits(targets, config.curve_limits) == (targets, [])


def test_curve_limit_lowers_the_knee_only(tmp_path):
    curve = enabled_curves(tmp_path).curve_limits[0]
    assert math.degrees(curve.upper(math.radians(0))) == pytest.approx(114.2)
    assert math.degrees(curve.upper(math.radians(90))) == pytest.approx(34.35)  # between 88: 36.5 and 92: 32.2
    assert math.degrees(curve.upper(math.radians(-130))) == pytest.approx(113.2)  # flat past the ends
    out, hit = apply_curve_limits({"R_hip_pitch": math.radians(89), "R_knee": math.radians(60)}, [curve])
    assert hit == ["R_knee_by_hip_pitch"] and out["R_hip_pitch"] == math.radians(89)
    assert math.degrees(out["R_knee"]) == pytest.approx(35.425)
    out, hit = apply_curve_limits({"R_hip_pitch": 0.0, "R_knee": math.radians(30)}, [curve])
    assert hit == [] and out["R_knee"] == math.radians(30)


def test_curve_and_pair_limits_never_fail_inside_the_work_box(tmp_path):
    """Every corner and middle of the leg work ranges: pair limits can be met and the knee ends under the curve."""
    config = enabled_curves(tmp_path)
    j = config.joints
    pick = lambda name: (j[name].work_limits_rad[0], sum(j[name].work_limits_rad) / 2, j[name].work_limits_rad[1])  # noqa: E731
    names = ["R_hip_yaw", "L_hip_yaw", "R_hip_roll", "L_hip_roll", "R_hip_pitch", "R_knee"]
    for values in itertools.product(*(pick(n) for n in names)):
        targets, _ = clip_to_limits(dict(zip(names, values)), j, use_work=True)
        targets, _ = apply_pair_limits(targets, config.pair_limits, j)
        targets, _ = apply_curve_limits(targets, config.curve_limits)
        assert targets["R_knee"] <= config.curve_limits[0].upper(targets["R_hip_pitch"]) + 1e-12
        assert j["R_knee"].soft_limits_rad[0] <= targets["R_knee"]


def test_robot_reports_the_curve_limit_when_it_clips(tmp_path):
    config = calibrated(enabled_curves(tmp_path))
    config.joints = type(config.joints)((n, config.joints[n]) for n in R_LEG)
    config.pair_limits = []
    config.curve_limits = config.curve_limits[:1]
    with Robot(config, port_handlers={"opencr": FakePort(servos_for(config))}, settle_s=0) as robot:
        robot.arm()
        pose = {n: 0.0 for n in R_LEG}
        pose.update(R_hip_pitch=math.radians(5), R_knee=math.radians(5))
        assert robot.command_positions(pose) == []
        pose.update(R_hip_pitch=math.radians(100), R_knee=math.radians(60))
        changed = robot.command_positions(pose, use_work=True, max_step_rad=math.inf)
        assert changed == ["R_knee_by_hip_pitch"]
        assert math.degrees(robot.last_command["R_knee"]) == pytest.approx(22.7)
        assert math.degrees(robot.last_command["R_hip_pitch"]) == pytest.approx(100.0)


def test_step_guard_never_carries_the_hip_over_the_curve(tmp_path):
    """Hip 40 -> 60 with knee 112 -> 72 is legal at both ends, but 7 deg steps on both joints would pass
    (47, 105) where the curve allows 87 (review 12-22). The hip waits until the knee is under the curve."""
    config = calibrated(enabled_curves(tmp_path))
    config.joints = type(config.joints)((n, config.joints[n]) for n in R_LEG)
    config.pair_limits = []
    curve = config.curve_limits[0]
    config.curve_limits = [curve]
    with Robot(config, port_handlers={"opencr": FakePort(servos_for(config))}, settle_s=0) as robot:
        robot.arm()
        pose = {n: 0.0 for n in R_LEG}
        robot.last_command.update(R_hip_pitch=math.radians(40), R_knee=math.radians(111))
        pose.update(R_hip_pitch=math.radians(60), R_knee=math.radians(70))
        path = []
        for _ in range(12):
            robot.command_positions(pose)  # default 7 deg step
            hip, knee = robot.last_command["R_hip_pitch"], robot.last_command["R_knee"]
            assert knee <= curve.upper(hip) + 1e-9, (math.degrees(hip), math.degrees(knee))
            path.append((round(math.degrees(hip), 1), round(math.degrees(knee), 1)))
        assert path[:4] == [(40.0, 104.0), (40.0, 97.0), (40.0, 90.0), (47.0, 83.0)] and path[-1] == (60.0, 70.0)


@pytest.mark.parametrize("start, goal", [((-60, 105.5), (-20, 109.5)), ((-100, 103.5), (-80, 104.5))])
def test_hip_never_stalls_on_a_bump_of_the_curve(tmp_path, start, goal):
    """Last command sitting on the curve where the curve dips ahead (review 12-22: the hip froze for good)."""
    config = calibrated(enabled_curves(tmp_path))
    config.joints = type(config.joints)((n, config.joints[n]) for n in R_LEG)
    config.pair_limits = []
    curve = config.curve_limits[0]
    config.curve_limits = [curve]
    with Robot(config, port_handlers={"opencr": FakePort(servos_for(config))}, settle_s=0) as robot:
        robot.arm()
        pose = {n: 0.0 for n in R_LEG}
        robot.last_command.update(R_hip_pitch=math.radians(start[0]), R_knee=min(math.radians(start[1]),
                                                                                  curve.upper(math.radians(start[0]))))
        pose.update(R_hip_pitch=math.radians(goal[0]), R_knee=math.radians(goal[1]))
        for _ in range(20):
            robot.command_positions(pose, use_work=True)
            hip, knee = robot.last_command["R_hip_pitch"], robot.last_command["R_knee"]
            assert knee <= curve.upper(hip) + 1e-9
        assert math.degrees(hip) == pytest.approx(goal[0])


def test_curve_enabled_must_be_true_or_false(tmp_path):
    bad = tmp_path / "enabled.yaml"
    bad.write_text(open(V24, encoding="utf-8").read().replace("    enabled: false\n    table_deg",
                                                             "    enabled: 1\n    table_deg", 1), encoding="utf-8")
    with pytest.raises(ValueError, match="write true or false"):
        load_config(str(bad))


def test_bus_refuses_a_port_another_program_has_open():
    import os
    pty = pytest.importorskip("pty")  # Linux / Jetson only; Windows has no pty
    from kitoru_hw.dxl_bus import DxlBus, DxlError
    master, slave = pty.openpty()
    try:
        name = os.ttyname(slave)
        first = DxlBus(name, motors={"m": (1, "XL430-W250")}, settle_s=0).open(check_models=False)
        try:
            with pytest.raises(DxlError, match="in use by another program"):
                DxlBus(name, motors={"m": (1, "XL430-W250")}, settle_s=0).open(check_models=False)
        finally:
            first.close()
        DxlBus(name, motors={"m": (1, "XL430-W250")}, settle_s=0).open(check_models=False).close()  # free again after close
        # the refusal comes before the second program opens the tty, so it cannot flush the first one's replies
        from kitoru_hw.dxl_bus import lock_port, release_port
        first = DxlBus(name, motors={"m": (1, "XL430-W250")}, settle_s=0).open(check_models=False)
        try:
            os.write(master, b"\xff\xff\xfd")
            with pytest.raises(DxlError, match="in use"):
                lock_port(name)
            assert first.port.ser.in_waiting == 3
        finally:
            first.close()
        release_port(lock_port(name))
    finally:
        os.close(master)
        os.close(slave)


def test_curve_table_is_checked_on_load(tmp_path):
    text = open(V24, encoding="utf-8").read()
    bad = tmp_path / "below.yaml"
    bad.write_text(text.replace("[112, 9.2], [114.5, 6.2]]", "[112, 9.2], [114.5, -1]]", 1), encoding="utf-8")
    with pytest.raises(ValueError, match="below the R_knee lower limit"):
        load_config(str(bad))
    bad.write_text(text.replace("[-112, 109.7], [-108, 107.7]", "[-108, 109.7], [-112, 107.7]", 1), encoding="utf-8")
    with pytest.raises(ValueError, match="rising x"):
        load_config(str(bad))
    bad.write_text(text.replace("    x: R_hip_pitch", "    x: R_hip_pitchh", 1), encoding="utf-8")
    with pytest.raises(ValueError, match="unknown joint R_hip_pitchh"):
        load_config(str(bad))


def test_policy_joint_order_check(tmp_path):
    check_joint_order(load_config(V24).joints, V24_ORDER)
    with pytest.raises(ValueError, match="not in table: head_nod.*not in policy: nod_crank"):
        check_joint_order(load_config(V20).joints, V24_ORDER)
    swapped = V24_ORDER[:]
    swapped[2], swapped[3] = swapped[3], swapped[2]
    with pytest.raises(ValueError, match="different order at #2 table R_hip_pitch / policy R_knee"):
        check_joint_order(V24_ORDER, swapped)
    with pytest.raises(ValueError, match="a name is repeated"):
        check_joint_order(V24_ORDER, V24_ORDER + ["L_elbow"])
    deploy = tmp_path / "getup_v24"
    deploy.mkdir()
    (deploy / "obs_layout_check.json").write_text(json.dumps({"joint_order": V24_ORDER}), encoding="utf-8")
    assert policy_joint_order(str(deploy)) == V24_ORDER
    (deploy / "obs_layout_check.json").write_text("{}", encoding="utf-8")
    with pytest.raises(ValueError, match="no joint_order"):
        policy_joint_order(str(deploy))


def test_policy_io_refuses_a_policy_for_another_body():
    config = calibrated(load_config(V20))
    port = FakePort(servos_for(config))
    with Robot(config, port_handlers={"opencr": port}, settle_s=0) as robot:
        with pytest.raises(ValueError, match="not in table: head_nod"):
            PolicyIO(robot, policy_joints=V24_ORDER)
        assert PolicyIO(robot).joint_names == list(config.joints)  # without policy_joints: unchanged behaviour
    assert not port.instructions(WRITE) and not port.instructions(SYNC_WRITE)


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


def test_servo_log_writes_csv_and_never_writes_to_servos(tmp_path, capsys):
    config = load_config(V24)
    servos = servos_for(config, R_knee={"temperature_c": 51}, R_hip_pitch={"voltage_v": 11.4})
    by_id = {s.motor_id: s for s in servos}
    by_id[config.joints["R_knee"].motor_id].set("PRESENT_LOAD_OR_CURRENT", -250)     # -25 % of stall
    by_id[config.joints["R_knee"].motor_id].set("PRESENT_PWM", 400)
    by_id[config.joints["R_hip_pitch"].motor_id].set("TORQUE_ENABLE", 1)            # held by someone else
    by_id[config.joints["R_ankle_roll"].motor_id].set("HARDWARE_ERROR_STATUS", 1 << 2)
    knee = config.joints["R_knee"]
    by_id[knee.motor_id].set("PRESENT_POSITION", knee.tick(math.radians(30)))
    port = FakePort(servos)
    clock = FakeClock()
    out = tmp_path / "log.csv"
    servo_log_tool.main(["--joints", ",".join(R_LEG), "--hz", "10", "--minutes", str(0.5 / 60), "--out", str(out),
                         "--note", "test", "--quiet"],
                        clock=clock, sleep=clock.sleep, port_handlers={"opencr": port}, settle_s=0)
    text = out.read_text(encoding="utf-8")
    header = [line for line in text.splitlines() if line.startswith("# ")]
    assert "config=config/joints_v24.yaml" in header[0] and "git=" in header[0] and header[-1] == "# note test"
    rows = list(csv.DictReader(line for line in text.splitlines() if not line.startswith("# ")))
    assert len(rows) == 5 * 6 and [r["joint"] for r in rows[:6]] == R_LEG
    k = next(r for r in rows if r["joint"] == "R_knee")
    assert (k["temperature_c"], k["load_pct"], k["current_a"], k["pwm_pct"]) == ("51", "-25.0", "", "45.2")
    assert float(k["position_deg"]) == pytest.approx(30, abs=0.1)
    hip = next(r for r in rows if r["joint"] == "R_hip_pitch")
    assert (hip["torque_on"], hip["voltage_v"]) == ("1", "11.4")
    assert next(r for r in rows if r["joint"] == "R_ankle_roll")["hardware_error"] == "4"
    # read only: no WRITE / SYNC WRITE packet went out and the torque someone else turned on is still on
    assert not port.instructions(WRITE) and not port.instructions(SYNC_WRITE)
    assert by_id[config.joints["R_hip_pitch"].motor_id].get("TORQUE_ENABLE") == 1
    summary = capsys.readouterr().out
    assert "R_knee" in summary and "overheating" in summary and f"saved {out}" in summary


def test_servo_log_stops_after_reads_keep_failing(tmp_path):
    config = load_config(V24)
    port = FakePort(servos_for(config))
    clock = FakeClock()
    original = port._handle

    def unplug_after_ping(packet):
        if packet[7] != 0x01:  # answer pings at open, then nothing
            port.drop_replies = 10 ** 6
        original(packet)

    port._handle = unplug_after_ping
    with pytest.raises(SystemExit):
        servo_log_tool.main(["--joints", "R_knee", "--minutes", "1", "--out", str(tmp_path / "x.csv"), "--quiet"],
                            clock=clock, sleep=clock.sleep, port_handlers={"opencr": port}, settle_s=0)
    assert not port.instructions(WRITE) and not port.instructions(SYNC_WRITE)
