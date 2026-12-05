"""shape_contact_hipwidth.py 와 같은 훑기에서 발판 테두리 띠(z -68.1 .. -64.1, 4 mm)를 빼고 발목 피치 · 롤만 다시 잼 —
발목 피치 − 를 줄이는 것이 테두리인지 보는 한 번짜리 검사(띠 전체를 빼므로 그 자리만 깎은 형상의 위 한계).
Run:  cd code_v17 && HIP_HALF_MM=40 ../sim/.venv/bin/python ../sim/tests/shape_contact_hipwidth_norim.py   (stdout 만, 2026-12-06 결과는 REDESIGN_TORQUE_STUDY.md 7절)
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ["HALVES"] = "40"
import shape_contact_hipwidth as S
import build4
from multiprocessing import Pool
drop = 0
for s in "RL":
    pn = f"{s}_foot_sole"; ss = S.L0[f"{s}_foot"]["parts"][pn]; keep = []
    for x in ss:
        if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] + 68.13) < 0.1 and abs(x[1][2] + 64.13) < 0.1:
            drop += 1; print("drop", s, [tuple(round(v, 1) for v in b) for b in build4.aabb(build4.sampled(x))], "inner loops", len(x[1][4])); continue
        keep.append(x)
    S.L0[f"{s}_foot"]["parts"][pn] = keep
print("dropped", drop)
H = (40.0, 39.0, 36.0, 35.0)
for h in H:
    S.MODELS[h] = S.Model(h)
T = [t for h in H for t in S.tasks(h) if t[1] in ("R_ankle_pitch -", "R_ankle_pitch +", "R_ankle_roll -", "R_ankle_roll +")]
with Pool(len(T)) as p:
    for r in p.map(S.sweep, T):
        print(f"no-rim h{r['half']:.0f} {r['sweep']:18s} first hit {r['first_hit']} {r['pair']} base {r['baseline']}")
