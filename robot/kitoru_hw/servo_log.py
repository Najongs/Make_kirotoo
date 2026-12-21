"""Read-only servo log: temperature, load (XL/XC) or current (XM), PWM, position, velocity, voltage.

Only Sync Read packets: nothing is written to any servo, so it is safe with torque on or off.
A control loop that already owns the port can call sample() itself every N cycles and keep the
same CSV format (one row per joint per sample).

XL430-W250 has no current sensor: register 126 is Present Load in 0.1 % of the stall torque,
so the CSV has load_pct for XL/XC and current_a for XM (control_table.MODELS has_current).
"""

from __future__ import annotations

import csv
import math
import time
from typing import Dict, Iterable, List, Optional

from . import control_table as ct
from .robot import Robot

COLUMNS = ("t_s", "joint", "id", "torque_on", "position_deg", "velocity_deg_s", "load_pct", "current_a",
           "pwm_pct", "voltage_v", "temperature_c", "hardware_error")


def _signed(block: bytes, start: int, size: int) -> int:
    return ct.to_signed(int.from_bytes(block[start:start + size], "little"), size)


def sample(robot: Robot, names: Optional[Iterable[str]] = None, t_s: float = 0.0) -> List[Dict[str, object]]:
    """One reading of every joint: three Sync Reads per bus (log block, torque enable, hardware error)."""
    names = list(robot.joints if names is None else names)
    groups: Dict[str, List[str]] = {}
    for name in names:
        groups.setdefault(robot.joints[name].bus, []).append(name)
    rows = {}
    address, length = ct.LOG_BLOCK
    for bus_name, group in groups.items():
        bus = robot.buses[bus_name]
        blocks = bus.sync_read(address, length, group)
        torque = bus.sync_read(ct.ITEMS["TORQUE_ENABLE"][0], 1, group)
        errors = bus.sync_read(ct.ITEMS["HARDWARE_ERROR_STATUS"][0], 1, group)
        for name in group:
            joint, b = robot.joints[name], blocks[name]
            raw_load = _signed(b, 2, 2)  # 126: load 0.1 % (XL/XC) or current 2.69 mA (XM)
            has_current = ct.MODELS[joint.model].has_current
            rows[name] = {
                "t_s": round(t_s, 4),
                "joint": name,
                "id": joint.motor_id,
                "torque_on": torque[name][0],
                "position_deg": round(math.degrees(joint.angle(_signed(b, 8, 4))), 3),
                "velocity_deg_s": round(math.degrees(joint.velocity(_signed(b, 4, 4))), 2),
                "load_pct": "" if has_current else round(joint.direction * raw_load * ct.LOAD_UNIT_PERCENT, 1),
                "current_a": round(joint.direction * raw_load * ct.CURRENT_UNIT_A, 4) if has_current else "",
                "pwm_pct": round(joint.direction * _signed(b, 0, 2) * ct.PWM_UNIT_PERCENT, 1),
                "voltage_v": round(int.from_bytes(b[20:22], "little") * ct.VOLTAGE_UNIT_V, 1),
                "temperature_c": b[22],
                "hardware_error": errors[name][0],
            }
    return [rows[name] for name in names]


class Summary:
    """Per joint: samples, first / max temperature, max |load| or |current|, lowest voltage, hardware errors seen."""

    def __init__(self):
        self.joints: Dict[str, Dict[str, float]] = {}
        self.failed_reads = 0

    def add(self, rows: Iterable[Dict[str, object]]):
        for row in rows:
            s = self.joints.setdefault(row["joint"], {"n": 0, "temp_first": row["temperature_c"], "temp_max": 0,
                                                       "effort_max": 0.0, "volt_min": math.inf, "hw_error": 0})
            s["n"] += 1
            s["temp_max"] = max(s["temp_max"], row["temperature_c"])
            effort = row["load_pct"] if row["load_pct"] != "" else row["current_a"]
            s["effort_max"] = max(s["effort_max"], abs(effort))
            s["volt_min"] = min(s["volt_min"], row["voltage_v"])
            s["hw_error"] |= row["hardware_error"]

    def lines(self) -> List[str]:
        out = [f"{'joint':15s} {'n':>6s} {'temp C first/max':>17s} {'max |load|':>11s} {'min V':>6s} hw error"]
        for name, s in self.joints.items():
            out.append(f"{name:15s} {s['n']:6d} {s['temp_first']:8d} / {s['temp_max']:<6d} {s['effort_max']:11.1f} "
                       f"{s['volt_min']:6.1f} {ct.describe_hardware_error(s['hw_error'])}")
        if self.failed_reads:
            out.append(f"failed reads (skipped samples): {self.failed_reads}")
        return out


def open_csv(path: str, header_lines: Iterable[str]):
    """CSV file with '# ' comment lines on top (config, git SHA, start time), then the column names."""
    file = open(path, "w", newline="", encoding="utf-8")
    for line in header_lines:
        file.write(f"# {line}\n")
    writer = csv.DictWriter(file, fieldnames=COLUMNS)
    writer.writeheader()
    return file, writer


def run(robot: Robot, writer, period_s: float, duration_s: float, names: Optional[Iterable[str]] = None,
        max_failures: int = 5, clock=time.monotonic, sleep=time.sleep, on_sample=None) -> Summary:
    """Sample every period_s until duration_s (0 = until Ctrl-C). A failed read is counted and skipped;
    max_failures in a row stops the log (bus lost)."""
    summary = Summary()
    start = clock()
    next_t = start
    failures = 0
    try:
        while True:
            now = clock()
            if duration_s and now - start >= duration_s:
                break
            try:
                rows = sample(robot, names, now - start)
            except RuntimeError as error:  # DxlCommError / DxlDisconnected
                failures += 1
                summary.failed_reads += 1
                if failures >= max_failures:
                    raise RuntimeError(f"{failures} failed reads in a row, log stopped: {error}") from error
            else:
                failures = 0
                writer.writerows(rows)
                summary.add(rows)
                if on_sample:
                    on_sample(rows)
            next_t += period_s
            delay = next_t - clock()
            if delay > 0:
                sleep(delay)
            else:
                next_t = clock()  # fell behind: do not try to catch up with a burst
    except KeyboardInterrupt:
        pass
    return summary
