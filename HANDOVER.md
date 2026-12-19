# 인수인계 — Make_kirotoo (2026-12-20 KST)

## 1. 하던 일
소유자 12-20 「모든 프로젝트 점검」 → 추린 다섯과 물음을 `docs/REVIEW_20261220.md` 에 적음. 제안만이고 설계 · 코드 · 출력 파일은 안 고쳤습니다. 그 앞 일은 v24 · PRINT_v4(12-16 끝).

## 2. 다음 한 걸음
- 소유자 답(현황판 열린 결정 5)을 받은 뒤에 시작합니다. 답이 30분 없어도 추천대로 가지 않습니다(소유자 직접 칸).
- 답이 a 면: v24 관절 표를 새 파일 `robot/config/joints_v24.yaml` 로(옛 표는 그대로) → 부품 · 나사 기록 장 → 서보 기록 도구. 무릎 · 고관절 한계는 시뮬에서 일어나기를 다시 잰 뒤에 겁니다.

## 3. 도는 것
없음.

## 4. 감시와 기다림
없음. 관제실 등록이 없어 보고는 비서 세션으로 보냈습니다.

## 5. 소유자 말
- 12-16 「변경되어도 되니까 하라고 해」 → 부품 나눔과 모양을 바꿨습니다.

## 6. 열린 것
- 현황판 「열린 결정」 1 · 2 · 3 · 5(5 가 이번 점검 물음).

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
