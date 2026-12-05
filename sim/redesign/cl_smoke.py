"""ZMP · DCM 되먹임 제어기(sim/walk/kw_sim)를 v21_rl 에 그대로 걸어 보는 시험(닫힌 고리 시뮬).
고친 곳(kw_* 파일은 안 고침, 여기서 바꿔 끼움): 모델 XML · 고리 표 v21(rd_common), Idx.legj 에서 팔꿈치 빼기, 물리 1 ms(v21_rl 은 2 ms 라
kw_sim 의 제어 칸 나누기 · 5 ms 기록 축이 어긋남), 발자국 폭 = 고관절 간격, 역기구학 「고관절 롤 없음」 방식(롤 범위 안쪽 2°).
python cl_smoke.py → results_cl.json"""
import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rd_common as R
import numpy as np
import kw_sim, kw_ctrl
from multiprocessing import Pool

_orig_ik = kw_ctrl.WholeBodyIK.__init__


def _ik(self, m):
    _orig_ik(self, m); self.has_roll = False


kw_ctrl.WholeBodyIK.__init__ = _ik


def one(job):
    name, v, stride, Ts, Td = job
    kw_sim.build_model = lambda **kw: R.build(v, timestep=0.001)[:2]
    w = R.width_of(v)
    kw_sim.make_steps = lambda n, s, yaw_step=0.0, ramp=2: kw_ctrl.make_steps(n, s, yaw_step=yaw_step, ramp=ramp, width=w)
    from run_tests import BASE
    c = dict(BASE); c.update(n_steps=14, stride=stride, Ts=Ts, Td=Td, record=True)
    try:
        o, Rr, m = kw_sim.run(**c)
    except Exception as e:
        return name, stride, {"error": repr(e)}
    sat = o.get("sat_frac", {})
    return name, stride, dict(fallen=o["fallen"], fall_t=o["fall_t"], steps_done=o["steps_done"], speed=o.get("speed_mps"),
                              sat_top=sorted(sat.items(), key=lambda kv: -kv[1])[:4], brief=kw_sim.brief(o))


if __name__ == "__main__":
    jobs = [(n, R.VARIANTS[n], s, Ts, Td) for n in ("base", "G_A+B+C+E", "arm_x0.5")
            for (s, Ts, Td) in ((0.1, 0.36, 0.14), (0.08, 0.3, 0.1), (0.0325, 0.45, 0.2))]
    with Pool(len(jobs)) as p:
        out = p.map(one, jobs)
    for r in out:
        print(r[0], r[1], r[2].get("brief", r[2]))
    json.dump([dict(variant=a, stride=b, **c) for a, b, c in out], open(os.path.join(R.HERE, "results_cl.json"), "w"), indent=1, default=str)
