# 인수인계 — Make_kirotoo (2026-12-30 KST)

## 1. 하던 일
12-30: 주간 디벨롭 검토. codex 후보 10개를 견줘 셋을 추렸고(`docs/DEVELOP_2026-12-30.md`) 구현은 안 했습니다. 소유자가 고르시면 그것만 시작합니다.

12-23 저녁: 소유자 답 91 a(무릎 곡선 한계는 실물에 일어나기를 처음 올릴 때 정책 kc2 와 같이 켬)와 kitoru-rl 결과 셋을 `docs/KNEE_LIMIT_20261223.md` 에 적고, 그때 할 일을 그 문서 한 절에 차례로 모았습니다. `enabled` 값은 `false` 그대로입니다. 서보 없이 kc2 배포본의 목표를 이 레포 코드와 견줘 보니, 무릎 한계는 같고 짝 한계 때문에 고관절 요 · 롤이 달랐습니다.

12-23 아침: 소유자 답 69(뽑은 부품 0개)를 `docs/BUILD_LOG_v24.md` 에 적었습니다. 아래는 12-22 에 한 일입니다.

12-20 점검 다섯 가운데 소유자 답 a(물음 65)의 세션 몫 ② ③ ⑤ 를 끝냈습니다. 실기 · 서보 명령 · 출력 파일 · 설계 고침은 하지 않았습니다.
- ② `robot/config/joints_v24.yaml`: 머리 `head_nod`, 짝 한계 v24 값, 무릎 곡선 한계(`curve_limits`, **꺼 둠**). `PolicyIO(policy_joints=…)` 가 정책 관절 순서가 다르면 거부합니다.
- ③ `docs/BUILD_LOG_v24.md`: 빈 기록 장. 만드는 스크립트 `docs/build_log/make_build_log_v24.py` 는 이미 있는 장을 덮지 않습니다.
- ⑤ `robot/tools/servo_log.py`: 읽기만 하는 기록 도구이고, 몸은 `robot/kitoru_hw/servo_log.py` 입니다. XL430 에는 전류 센서가 없어 부하 %(Present Load)를 적습니다.

## 2. 다음 한 걸음
- 소유자가 한쪽 다리를 뽑아 조립합니다. 소유자가 한 줄로 말씀하시면 세션이 `docs/BUILD_LOG_v24.md` 의 그 칸에 날짜와 함께 적습니다.
- 소유자가 로그 CSV 경로를 주시면 세션이 그 파일을 읽어 온도 · 부하를 정리합니다.
- 실물에 일어나기를 올릴 때가 되면 `docs/KNEE_LIMIT_20261223.md` 「실물에 일어나기를 처음 올릴 때」를 차례대로 합니다. 그 전에는 `enabled` 를 켜지 않습니다.
- 짝 한계를 건 kc2 는 kitoru-rl 이 12-25 에 재어 불합격입니다(그 문서 2번에 적음). 푸는 후보가 디벨롭 글 둘째입니다.

## 3. 도는 것
없음.

## 4. 감시와 기다림
- 관제실 등록이 없습니다(`/sync_this` 안 함). 보고는 비서 세션으로 보냈습니다.
- 소유자 답을 기다리는 것: 현황판 열린 결정 1 · 2 · 3.

## 5. 소유자 말
- 12-23 「90 a 91 a」 → 91 a = 무릎 한계는 지금 꺼 두고, 실물에 일어나기를 처음 올릴 때 kc2 와 같이 켬.
- 12-22 「69 하나도 안뽑음 전부 새로 뽑을 예정임.」 → v24 부품 0개.
- 12-20 「61 a 62 a 63 a 64 a 65 a」 → 65 a = ① 소유자가 한쪽 다리부터 · ② ③ ⑤ 는 세션 · ④ 는 필요할 때.

## 6. 열린 것
- 현황판 「열린 결정」 1 · 2 · 3.
- 곡선 한계는 명령 각으로 자릅니다. 정책이 목표를 멀리 주는 것을 막으면 힘이 줄 수 있어, 12-23 까지 잰 것은 명령 각으로 자르는 판뿐이고, 실제 각으로 자르는 판은 안 쟀습니다.
- 12-22 검토(reviewer) 결함 넷 중 셋을 고쳤습니다: 걸음 제한 뒤 곡선을 다시 보고 넘으면 무릎을 먼저 내리고, 한 걸음으로 못 내리면 그 주기만 고관절을 멈춤(곡선 혹에서 영원히 멈추던 것도 재검토로 고침) · `DxlBus.open` 과 `scan_ids.py` 가 열기 전에 장치를 배타 잠금(두 번째 프로그램이 버퍼를 비우기 전에 거부) · 곡선 `enabled` 는 true/false 만.
- 잠금 밖: `tools/jetson/*.py` · `legacy/` 는 PortHandler 를 직접 써서 잠금을 안 거칩니다 — 다른 도구가 도는 동안 띄우지 않습니다.
- 남은 것: 짝 한계는 아직 걸음 제한 뒤 다시 안 봅니다(옛 구조 그대로). `PolicyIO(policy_joints=…)` 는 선택 인자 — 실물 실행 스크립트를 만들 때 반드시 넘깁니다. 한계는 목표 끝점만 보고, 목표가 크게 뛰면 서보가 지나가는 길은 못 막습니다(일어나기는 `max_step=inf`).

## 7. 건드리면 안 되는 것
- `out20/PRINT_v3/`, v23 파일, `robot/config/joints_v20.yaml`(v3 몸 · v23 정책용으로 그대로 둠).
- `build20.py __main__` 과 전체 `export_parts.py build20` 은 돌리지 않습니다.
- `docs/BUILD_LOG_v24.md` 는 `--force` 로 다시 만들지 않습니다(기록이 지워집니다).

## 8. 글에 없는 것
- 시험: `robot/` 에서 `uv run --no-project --python 3.12 --with pytest --with pyyaml --with dynamixel-sdk python -m pytest -q -p no:cacheprovider --basetemp=tmp/pytest` → 124 통과(12-22).
- 무릎 곡선 표는 `/raid/kiro-ai/kiro_v24/venv/bin/python sim/knee_hip_curve_v24.py` 로 다시 만듭니다. 결과는 `sim/model/knee_hip_curve_v24.json` 이고, YAML 표는 손으로 옮겨야 합니다. 형상을 고치면 다시 돌립니다.
- 짝 한계 v24 값은 `kitoru_v24_rl.xml` 충돌 모양으로 잰 것이고, 실제 형상보다 조금 일찍 닿습니다. 잰 값(오른다리 기준):

  | 관절 | 처음 닿는 각 |
  |---|---|
  | 롤 한쪽 | 5.25° |
  | 롤 두 다리 같이 | 2.75° 씩 |
  | 요 한쪽 | 21.5° |
  | 요 두 다리 같이 | 10.25° 씩 |
  | 요 −7.5° 일 때 롤 | 3.25° |
  | 요 −14.9° 일 때 롤 | 1.5° |

- `code_v24/` 는 `/raid/kiro-ai/kiro_v24/venv/bin/python` 으로 돌립니다. 서보 STEP 은 원 체크아웃의 `references/` 를 읽으니, 새 작업 폴더에서는 링크가 필요합니다.

## 9. 읽을 곳
1. `STATUS.md`
2. `docs/REVIEW_20261220.md`
3. `robot/README.md` 6절(v24 는 `--config config/joints_v24.yaml`)
4. `docs/BUILD_LOG_v24.md`
5. `docs/KNEE_LIMIT_20261223.md`
