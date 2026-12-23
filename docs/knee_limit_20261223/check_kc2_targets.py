"""일어나기 배포본 getup_v24_kc2_s0 의 서보 목표를 이 레포 코드가 똑같이 만드는지 — 서보 없이, 파일도 안 고침.

robot/ 에서: uv run --no-project --python 3.12 --with numpy --with pyyaml --with dynamixel-sdk python ../docs/knee_limit_20261223/check_kc2_targets.py <kitoru-rl>/deploy/getup_v24_kc2_s0
곡선 한계는 메모리 안에서만 켠다(joints_v24.yaml 의 enabled 는 그대로).
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "robot"))
from kitoru_hw.joints import load_config
from kitoru_hw.policy_io import check_joint_order, policy_joint_order
from kitoru_hw.safety import apply_curve_limits, apply_pair_limits, clip_to_limits

deploy = Path(sys.argv[1])
layout = json.loads((deploy / "obs_layout_check.json").read_text())
cfg = load_config("config/joints_v24.yaml")
names = list(cfg.joints)
check_joint_order(names, policy_joint_order(str(deploy)))
work = np.degrees([cfg.joints[n].work_limits_rad for n in names])
print("관절 순서 같음 · 작업 범위 차이 최대", round(float(np.abs(work - layout["ctrl_range_deg"]).max()), 4), "°")
v = np.load(deploy / "test_vectors.npz")
want = v["ctrl_target_rad"]
raw = np.array(layout["default_pos_rad"]) + layout["action_scale"] * v["action"]
print("꺼진 채로 둔 설정:", [c.enabled for c in cfg.curve_limits])
for curve_on in (False, True):
    for c in cfg.curve_limits: c.enabled = curve_on
    for pair_on in (False, True):
        out, npair, ncurve = [], 0, 0
        for q in raw:
            t, _ = clip_to_limits(dict(zip(names, map(float, q))), cfg.joints, True, True)
            if pair_on:
                t, hit = apply_pair_limits(t, cfg.pair_limits, cfg.joints); npair += bool(hit)
            t, hit = apply_curve_limits(t, cfg.curve_limits); ncurve += bool(hit)
            out.append([t[n] for n in names])
        diff = np.degrees(np.abs(np.array(out) - want))
        bad = [f"{names[j]} {diff[:, j].max():.2f}°" for j in np.where(diff.max(0) > .02)[0]]
        print(f"무릎 한계 {'켬' if curve_on else '끔'} · 짝 한계 {'켬' if pair_on else '끔'}: 최대 차이 {diff.max():.4f}° · 무릎 잘린 걸음 {ncurve} · 짝 한계 걸린 걸음 {npair} / {len(raw)} · 다른 관절 {bad}")
