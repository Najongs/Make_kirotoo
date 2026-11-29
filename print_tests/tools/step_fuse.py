"""부품 STEP 의 겹친 솔리드들을 솔리드 하나로 합친다(gmsh/OpenCASCADE fuse) — 슬라이서가 몸체마다 따로 벽을 두르지 않게.

설계 솔리드는 판 위에 덧판 · 보스를 겹쳐 쌓고, 두께 방향으로 두 겹(예: 정강이 앞판 1.85 + 2.0 = 3.85)으로 맞닿게
나뉜 판도 있다. 합치지 않은 STL 을 슬라이서가 몸체별로 따로 자르면 한 판이 얇은 벽 두 장으로 뽑힐 수 있다
(소유자 2026-11-29 「서보 옆 판이 너무 얇아 부러짐」, 메시 단면에 1.9–2.0 mm 판 두 장으로 보임).

사용: LD_LIBRARY_PATH=sim/tmp/glu uv run -q --no-project --python 3.12 --with gmsh --with numpy \
          python -I print_tests/tools/step_fuse.py <in.stp> [<out.stp>]     (out 없으면 덮어씀)
합친 뒤 솔리드 수 · 부피(합치기 전 합 / 뒤)를 찍는다. 합친 결과가 솔리드 1개가 아니면 종료 코드 1.
"""
import sys, gmsh

src = sys.argv[1]; dst = sys.argv[2] if len(sys.argv) > 2 else src
gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
vols = [v for v in gmsh.model.occ.importShapes(src) if v[0] == 3]
gmsh.model.occ.synchronize()
v0 = sum(gmsh.model.occ.getMass(*v) for v in vols)
if len(vols) > 1:
    out, _ = gmsh.model.occ.fuse(vols[:1], vols[1:])
    gmsh.model.occ.synchronize()
else:
    out = vols
out = [v for v in gmsh.model.getEntities(3)]
v1 = sum(gmsh.model.occ.getMass(*v) for v in out)
gmsh.write(dst)
gmsh.finalize()
print(f"{src}: solids {len(vols)} -> {len(out)}, volume sum {v0 / 1000:.2f} -> union {v1 / 1000:.2f} cm3")
sys.exit(0 if len(out) == 1 else 1)
