"""키로 v3 전체 조립 STEP (설계 조립도, 모든 관절 0°) -> out20/kiro_v3_assembly.stp

usage (code_v17/):  [ASM_CACHE=<dir>] ../sim/.venv/bin/python assembly_step_v3.py
  - 형상: build21_arm.build_model() 하나 = 다리 build20 (v23, 반폭 HIP_HALF_MM 36) + 몸통 · 머리 build21_body
    + 팔꿈치 팔 build21_arm — 조립도 assembly_drawing_v3.py 와 같은 모델. 서보는 공식 XL430 STEP 으로 바꿔 넣는다(build20.write).
  - 옛 out20/biped_robot_v20.stp (11-28, build20.py __main__) 은 다리 v20 · 반폭 40 · 몸통 v20 이라 낡았다. build20.py __main__ 은
    model.json · build20_log.json 도 덮으므로 쓰지 않는다. 부품 STEP(out20/print_parts) 은 건드리지 않는다.
  - ASM_CACHE: assembly_drawing_v3.py 가 쓰는 model.pkl(빌드 커밋 태그)을 같이 쓴다.
"""
import os, sys, pickle, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "out20", "kiro_v3_assembly.stp")


def build_commit():
    return subprocess.check_output(["git", "-C", ROOT, "log", "-1", "--format=%h %ad", "--date=short", "--",
                                    "code_v17/build20.py", "code_v17/build21_body.py", "code_v17/build21_arm.py",
                                    "code_v17/arm21.py"], text=True).strip()


def main():
    import build20
    commit, cache = build_commit(), os.environ.get("ASM_CACHE")
    fp = os.path.join(cache, "model.pkl") if cache else None
    m = None
    if fp and os.path.exists(fp):
        d = pickle.load(open(fp, "rb"))
        if isinstance(d, dict) and d.get("commit") == commit:
            m = d["model"]
    if m is None:
        import build21_arm
        m = build21_arm.build_model()
    links, joints, _ = m
    yaw = [j["point_mm"] for j in joints if j["name"] in ("R_hip_yaw", "L_hip_yaw")]
    assert all(abs(abs(p[1]) - build20.HIP_HALF_MM) < 1e-6 for p in yaw), yaw
    w = build20.write(links, OUT)
    print("wrote", OUT, "links", len(links), "parts", sum(len(L["parts"]) for L in links.values()),
          "entities", w.n, "build", commit, "hip half", build20.HIP_HALF_MM, "step log", build20.B19.LOG.get("step"))


if __name__ == "__main__":
    main()
