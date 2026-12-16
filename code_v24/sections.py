"""부품마다 힘이 흐르는 방향으로 5 mm 마다 자른 단면 넓이 — 가장 얇은 허리를 찾는다."""
import sys, numpy as np, model as M
AXIS = dict(leg_yaw=2, leg_roll=2, leg_link=2, leg_ankle=0, foot_R=2, arm_upper=2, arm_fore=2, head_shell=2, deck=0, chest=2, pelvis=2)
if __name__ == "__main__":
    P = {n: M.to_mesh(f()) for m in M.modules() if hasattr(m, "PARTS") for n, f in m.PARTS.items() if n in AXIS}
    for n, m in P.items():
        a = AXIS[n]; nrm = np.eye(3)[a]; lo, hi = m.bounds[:, a]; hs = np.arange(lo + 1, hi - .5, 2.5)
        S = [s.area if s is not None else 0 for s in m.section_multiplane([0, 0, 0], nrm, hs)]
        i = np.argsort(S)[:3]; print(f"{n:11s} 얇은 단면(mm²) " + ", ".join(f"{S[k]:.0f} @{hs[k]:.0f}" for k in i) + f"   끝 8 mm 뺀 안쪽 최소 {min((x,h) for x,h in zip(S,hs) if lo+8<h<hi-8)}")
