"""무릎과 고관절 앞뒤를 같이 굽힐 때 v24 학습 모델이 처음 닿는 각, 그리고 일어나기 정책이 그 각을 넘겨 명령하는 횟수.

/raid/kiro-ai/kiro_v24/venv/bin/python docs/review_20261220/knee_hip_contact.py <kitoru-rl>/deploy/getup_v24_ft2_s1/test_vectors.npz
각도는 도. 닿음은 sim/model/kitoru_v24_rl.xml 의 충돌 모양(실제 형상보다 조금 일찍 닿는다)으로 본다.
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

m = mujoco.MjModel.from_xml_path(str(Path(__file__).parents[2] / "sim/model/kitoru_v24_rl.xml"))
d = mujoco.MjData(m)
adr = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("R_hip_pitch", "R_knee")}


def first_knee(hip):
    for knee in np.arange(0, 117.1, 1):
        d.qpos[:] = m.qpos0
        d.qpos[2] = 3
        d.qpos[adr["R_hip_pitch"]], d.qpos[adr["R_knee"]] = np.radians(hip), np.radians(knee)
        mujoco.mj_forward(m, d)
        if any(c.dist < 0 for c in d.contact[:d.ncon]):
            return knee
    return 117.0


H = np.arange(-116, 114, 4)
K = np.array([first_knee(h) for h in H])
print("고관절:무릎 처음 닿음", " ".join(f"{h}:{k:.0f}" for h, k in zip(H, K)))
if len(sys.argv) > 1:
    v = np.load(sys.argv[1], allow_pickle=True)
    tgt, pos = np.degrees(v["ctrl_target_rad"]), np.degrees(v["obs"][:, 6:23])   # 관측: 중력 3 · 각속도 3 · 관절 각 17(모두 기본자세 0)
    for s, h, k in (("오른", 2, 3), ("왼", 8, 9)):
        over = tgt[:, k] - np.interp(tgt[:, h], H, K)
        real = pos[:, k] - np.interp(pos[:, h], H, K)
        print(f"{s}다리: 명령이 닿는 각을 넘은 순간 {(over > 0).sum()}/{len(over)}(5° 넘게 {(over > 5).sum()}), "
              f"실제 각이 닿는 각의 3° 안 {(real > -3).sum()}/{len(real)}, 실제 가장 많이 넘음 {real.max():.1f}°")
        for i in np.where((over > 0) | (real > -3))[0]:
            print(f"   {i:2d}번째: 명령 고관절 {tgt[i, h]:.0f} 무릎 {tgt[i, k]:.0f} · 실제 고관절 {pos[i, h]:.0f} 무릎 {pos[i, k]:.0f}")
