# 인수인계 — Make_kirotoo (2026-12-16 KST)

## 1. 하던 일
소유자 12-16 「전체 모델링 개선 디자인 수정 버전으로 조립과 출력에 좀 더 원할하게 하면서 단순화」 → v24 · PRINT_v4 끝.
- 견준 표 `out24/COMPARE_v3_v24.md`, 뽑을 파일 `out24/PRINT_v4/`, 조립도 `out24/assembly_drawing/`.

## 2. 다음 한 걸음
- 소유자가 v3 를 마저 조립할지 v4 로 새로 뽑을지 정합니다(현황판 열린 결정 4).
- v4 로 가면 kitoru-rl(DGX_2)에서 `sim/model/kitoru_v24_rl.xml` 로 다시 학습하고, `robot/config/joints_v20.yaml` 을 v24 값으로 새로 만듭니다.

## 3. 도는 것
없음.

## 4. 감시와 기다림
없음. 관제실 등록이 없어 보고는 비서 세션으로 보냈습니다.

## 5. 소유자 말
- 12-16 「변경되어도 되니까 하라고 해」 → 부품 나눔과 모양을 바꿨습니다.

## 6. 열린 것
- 현황판 「열린 결정」 넷.

## 7. 건드리면 안 되는 것
- `out20/PRINT_v3/` 와 v23 파일(소유자 출력 중), `robot/config/joints_v20.yaml`.
- `build20.py __main__` 과 전체 `export_parts.py build20` 은 돌리지 않습니다.

## 8. 글에 없는 것
- `code_v24/` 는 `/raid/kiro-ai/kiro_v24/venv/bin/python` 으로 `code_v24` 안에서 돌립니다(build123d · manifold3d · python-fcl · mujoco). 서보 STEP 은 원 체크아웃의 `references/` 를 읽으니 새 작업 폴더에서는 링크가 필요합니다.
- 형상을 고친 뒤 차례: `check.py` → `order.py` → `support.py` → `export_print.py --asm` → `strength_time.py` → `steps_render.py` → `assembly_drawing_v24.py` → `compare_figs.py` → `print_readme.py`, 시뮬은 `sim/export_mjcf_v24.py` · `export_mjcf_v24_rl.py` · `check_v24.py`.
- 서 있기 검사는 위치 게인 20 에서입니다. 6.4 로는 v23 도 v24 도 약 1.2초에 넘어집니다.

## 9. 읽을 곳
1. `STATUS.md`
2. `out24/COMPARE_v3_v24.md`
3. `out24/PRINT_v4/README.md`
4. `out24/DESIGN_v24.md`
