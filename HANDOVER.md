# 인수인계 — Make_kirotoo (2026-11-29 22:30 KST · 옛 세션 808c572c)

## 1. 하던 일
v22 설계(XL430-W250-T 17개, 팔꿈치 팔)를 실물 출력 · 조립에서 부러지지 않게 다듬고, DGX_2 의 kitoru-rl 결과를 설계 · 로봇 코드에 옮기는 일. 이번 묶음에서 한 것:
- **정강이 프레임 보강(9e9fce5):** 서포트 떼다 부러진 자리에 닫힌 뒷벽과 45° 지붕을 넣었습니다. 서포트 없이 나옵니다.
- **출력 STL 52개 합치기(694c39b):** 모두 솔리드 하나로 합쳤습니다(`print_tests/tools/step_fuse.py`). 예를 들어 정강이 앞판은 1.85 + 2.0 mm 두 몸체로 나뉘어 있어서, 슬라이서가 얇은 벽 두 장으로 뽑을 위험이 있었습니다.
- **로봇 설정 `robot/config/joints_v20.yaml`(v22 내용):**
  - `duty:` 걷기 비율 2차 정정(0.3 m/s 18 % · 0.1 m/s 45 % · 옆걸음 25 %)과 yaw 바깥 고리 값.
  - IMU 수평 영점 보정 `imu.r_level`, 값은 `tools/imu_level.py` 가 씁니다.
- **kitoru-rl:** 현황판 「지금 가설」(71812fc)을 채우고 관제실 스레드에 답했습니다.

## 2. 다음 한 걸음
- 설계에 열린 것을 차례로:
  - 정강이 프레임 상자 윗단(출력 높이 68)의 약한 층: 단면 259 mm²
  - 반바지 벽 1.2 mm
  - Jetson B01 맞춤(STEP 이나 실측이 필요해서 소유자 몫)
  - 팔 문서 `out21_arm/ARM_ELBOW_v21.md` 5–8절의 옛 숫자
  - 걷기 팔 자세(어깨 −15° / −25°)
- STEP 을 다시 내보내면 여러 솔리드로 돌아갑니다. 그때마다 아래 순서를 다시 밟습니다:
  1. `LD_LIBRARY_PATH=sim/tmp/glu uv run -q --no-project --python 3.12 --with gmsh --with numpy python -I print_tests/tools/step_fuse.py <stp>`
  2. `stl_parallel.sh`
  3. `ln -f` 로 `out20/PRINT_v2/` 하드링크 다시 잇기
  4. `step_audit.py`
  5. `print_sheet.py out20/PRINT_v2`
- 조립 뒤 할 일:
  - 실물 서보 열 시간상수와 회전자 관성을 재서 `duty:` 를 다시 계산하고 kitoru-rl 에 넘깁니다.
  - IMU 는 `r_board_chip` 을 정하고(README 3.1 ②③) 이어서 `imu_level.py --save` 를 돌립니다.

## 3. 도는 것
- 이 세션이 띄운 서브에이전트는 없습니다(모두 끝).
- DGX_2 RC 세션 「DGX_2 설치 작업 지시」: kitoru-rl 을 계속 돌립니다(소유자가 「끝」이라 할 때까지). 지금 도는 것은 시험 70(일어나기에서 IMU 치우침 · 관측 잡음 흔들기, 카드 0 · 2, 23:55 KST 끝 예상)입니다.
- 이 RC 세션은 결과를 cross-session 메시지로 메인에 보냅니다.

## 4. 감시와 기다림
- 걸어 둔 감시는 없습니다.
- DGX_2 메시지가 오면 다음을 합니다:
  - 설계 · 로봇 설정에 옮길 것이 있으면 옮깁니다(yaml `duty:` · README · 키트 문서).
  - 좋은 결과(영상)는 `project_media_put(project="kitoru-rl", cwd=kitoru-rl)` 로 올리고 SendUserFile 로도 보냅니다.

## 5. 소유자 말
- 「Shank frame 은 아직도 너무 잘 부러지는 구조 … 서포터 떼다가 부러졌어 또」 → 보강 끝(9e9fce5), PRINT_v2 에 넣었습니다.
- 「v2 바꿔줘」 → 정강이 최종본으로 바꿨고, 이어서 52개 모두 합친 파일로 바꿨습니다(694c39b).
- 「서보가 없어 나는. 그냥 지금 정해 준 XL430-W250-T 로 해」 → 서보를 바꾸거나 사자는 안은 쓰지 않습니다. 열은 걷기 · 쉬기 비율로 풉니다.
- 「DGX2 는 알아서, 너는 설계에 집중」 · 시드는 최대 2개.
- 비서(관제실 「진행」): kitoru-rl 「지금 가설」 채우기 → 끝(71812fc, 스레드 `20261129-ask-q-0xr3` 에 그림과 함께 답함).

## 6. 열린 것
- 소유자 몫:
  - Jetson B01 STEP 이나 실측
  - 고관절 간격 좁히기(반폭 40 → 30 mm) 검토 여부. 추천하지 않고, 실물 측정을 먼저 합니다.
  - 서포트 106 mm² 를 허용할지(옛 줄, 11-28 서포트 없애기로 거의 해소)
- DGX_2 에 넘겨 둔 것:
  - 좌우 고관절 피치 비대칭(왼 0.91 대 오른 0.74 N·m) 원인
  - 회전자 관성 분포를 실물에 가깝게 바꾼 걷기 비율 재계산
  - 자이로 치우침 · 지연을 넣은 yaw 고리 시험

## 7. 건드리면 안 되는 것
- `robot/legacy/XL430_robot_base.py`(원본)와 `references/`(git 제외 원본 STEP · 사진).
- 전체 `export_parts.py build20` 은 돌리지 않습니다(몸통 · 머리 공차를 되돌림). 다리는 3번째 인자로 조각만 돌립니다.
- PRINT_v2 STL 은 git 제외 하드링크입니다. 원본은 `out20/print_parts_stl/` · `out21_arm/print_parts_stl/` 입니다.

## 8. 글에 없는 것
- 진행 중인 STEP 을 PRINT_v2 에 넣으면 안 됩니다. 에이전트 확인 없이 중간본을 두 번 넣었다가 되돌린 적이 있습니다(뒤집힌 모따기 · 겹친 덧판).
- 이름 충돌을 조심합니다: `out20/print_parts/arm_*_horn_adapter` 는 옛 v20 팔(안 뽑음)이고, PRINT_v2 의 팔은 `out21_arm/` 판입니다.
- 손 틀(`arm_*_hand_frame`)에는 닫힌 칸 두 개가 원래 있습니다(문서 9절 8). 그래서 STEP 에 BREP_WITH_VOIDS 로 쓰입니다.
- 시뮬 접촉 solref 0.02 s 는 무른 값이라, 넘어질 때 힘은 실제 값이 아닙니다.
- 소유자는 시간이 없습니다. 짧게, 출력할 수 있는지부터 말합니다. A/B 를 말하면 각각 무엇인지 풀어 씁니다.

## 9. 읽을 곳
`STATUS.md` → `CLAUDE.md` → `out20/PRINT_v2/README.md` → `out20/LEG_PRINT_KIT_R.md` 맨 위 절 → `out20/BODY_HEAD_PRINT_KIT.md` 맨 위 절 → `robot/README.md` 3.1 · 6절 → `out21_arm/ARM_ELBOW_v21.md` → kitoru-rl `STATUS.md` · `deploy/*/DEPLOY.md`
