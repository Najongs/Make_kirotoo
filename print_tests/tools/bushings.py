"""베어링 대신 끼우는 출력 부시(미끄럼 고리). 바깥지름 = 베어링 바깥지름(같은 자리에 그대로 들어감), 안지름 = 축 + 돌아갈 틈.
usage: LD_LIBRARY_PATH=sim/tmp/glu uv run --no-project --python 3.12 --with gmsh python -I print_tests/tools/bushings.py out20/bushing_stl"""
import sys, os, gmsh
out = sys.argv[1]
# 이름: (바깥지름, 안지름, 폭) mm. 11-30 고침(소유자 프린터 ±0.4 가정):
#   바깥 = 베어링 바깥 − 0.4(자리 반지름 틈 0.1 + 0.2 → 손으로 넣고 순간접착제로 고정, 부시는 자리에서 돌지 않음)
#   안   = 축 + 0.6(반지름 0.3, 출력 구멍이 작게 나오면 줄 · 사포로) — 6805 자리 축은 요 허브 Ø24.2(LEG_PRINT_KIT 맞춤표 5, 반지름 12.1),
#          688 은 강철 목 축 Ø8 → 안 8.4(옛 값 유지, 드릴 8.5), 684 는 강철 귀 축 Ø4 → 안 4.4(드릴 4.5)
RINGS = {"bushing_6805_hip_yaw": (36.6, 24.8, 7.0), "bushing_688_neck": (15.6, 8.4, 5.0), "bushing_684_ear": (8.6, 4.4, 4.0)}
for name, (do, di, w) in RINGS.items():
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
    a = gmsh.model.occ.addCylinder(0, 0, 0, 0, 0, w, do / 2); b = gmsh.model.occ.addCylinder(0, 0, -1, 0, 0, w + 2, di / 2)
    gmsh.model.occ.cut([(3, a)], [(3, b)]); gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 48); gmsh.option.setNumber("Mesh.MeshSizeMax", 1.0)
    gmsh.model.mesh.generate(2); gmsh.option.setNumber("Mesh.Binary", 1)
    gmsh.write(os.path.join(out, name + ".stl")); gmsh.finalize(); print(name, do, di, w)
