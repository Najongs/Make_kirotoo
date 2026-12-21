"""v24 무릎을 고관절 피치에 따라 어디까지 굽힐 수 있나 — 실물 관절 표(robot/config/joints_v24.yaml curve_limits)용 표.

/raid/kiro-ai/kiro_v24/venv/bin/python sim/knee_hip_curve_v24.py   (레포 루트에서)
→ sim/model/knee_hip_curve_v24.json, 그리고 YAML 에 붙일 줄을 찍는다.

- 닿음은 sim/model/kitoru_v24_rl.xml 의 충돌 모양으로 본다. 다른 관절은 모두 0°. 충돌 거름 때문에 정강이 대 고관절 롤 · 허벅지 쌍은
  안 보인다 — 실제 형상 값(sim/coupled_range.py, out24/COMPARE_v3_v24.md: 고관절 −110 · −60 · +30 · +60° 에서 112 · 108.5 · 116 · 78.5°)과
  견줘 표가 그보다 안쪽인지 아래에서 확인한다.
- 오른다리로 잰다. 왼다리는 거울이라 같은 부호 · 같은 표(두 다리 모두 고관절 + · 무릎 + 가 같은 뜻, 시뮬 관절 축이 거울).
- 무릎은 0.25° 칸으로 훑어 처음 닿은 칸을 쓴다(그래서 실제 여유는 1.25–1.5°).
- 4° 칸마다 「양옆 칸까지 합쳐 가장 먼저 닿는 각 − 여유」를 적어, 칸 사이를 직선으로 이어도 1° 로 잰 실제 곡선을 넘지 않는지 확인한다.
"""
import json
import math
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
m = mujoco.MjModel.from_xml_path(str(ROOT / "sim/model/kitoru_v24_rl.xml"))
d = mujoco.MjData(m)
adr = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("R_hip_pitch", "R_knee")}
MARGIN = 1.5  # 다른 한계와 같은 여유(°)


def first_knee(hip, step=0.25):
    for knee in np.arange(0, 117.01, step):
        d.qpos[:] = m.qpos0
        d.qpos[2] = 3
        d.qpos[adr["R_hip_pitch"]], d.qpos[adr["R_knee"]] = np.radians(hip), np.radians(knee)
        mujoco.mj_forward(m, d)
        if any(c.dist < 0 for c in d.contact[:d.ncon]):
            return float(knee)
    return 117.0


fine_h = np.arange(-119, 117, 1.0)   # 고관절 소프트 한계 −117.6 / +114.5 바깥까지
fine_k = np.array([first_knee(h) for h in fine_h])
grid = np.arange(-116, 113, 4.0)
grid = np.concatenate([[-118.0], grid, [114.5]])
bound = []
for i, h in enumerate(grid):
    lo = grid[i - 1] if i else h - 4
    hi = grid[i + 1] if i + 1 < len(grid) else h + 4
    window = fine_k[(fine_h >= lo) & (fine_h <= hi)]
    bound.append(math.floor((float(window.min()) - MARGIN) * 10 + 1e-9) / 10)   # 0.1° 로 내림(여유가 줄지 않게)
bound = np.array(bound)
inside = (fine_h >= grid[0]) & (fine_h <= grid[-1])
excess = np.interp(fine_h[inside], grid, bound) - (fine_k[inside] - MARGIN)
print(f"표 칸 {len(grid)}개, 칸 사이 직선이 (1° 곡선 − 여유)를 가장 많이 넘는 양 {excess.max():.2f}° (0 이하여야 함)")
assert excess.max() <= 1e-9
for h, k in ((-110, 112.0), (-60, 108.5), (30, 115.75), (60, 78.5)):   # sim/model/coupled_range_v23_v24.json v24 (실제 형상)
    b = float(np.interp(h, grid, bound))
    print(f"고관절 {h}°: 표 {b:.1f}° · 실제 형상 닿음 {k}° · 여유 {k - b:.1f}°")
    assert b <= k - 1.0
out = {"model": "sim/model/kitoru_v24_rl.xml", "margin_deg": MARGIN, "other_joints_deg": 0,
       "fine_hip_deg": fine_h.tolist(), "fine_first_knee_deg": fine_k.tolist(),
       "table_deg": [[float(h), float(b)] for h, b in zip(grid, bound)]}
(ROOT / "sim/model/knee_hip_curve_v24.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
rows = [f"[{h:g}, {b:g}]" for h, b in zip(grid, bound)]
print("    table_deg: [  (joints_v24.yaml 두 곡선 한계에 붙일 줄)")
print(",\n".join("      " + ", ".join(rows[i:i + 6]) for i in range(0, len(rows), 6)) + "]")
