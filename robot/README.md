# 키토루 서보 제어 기초 코드 (`robot/`)

PC 나 Jetson Nano 에서 OpenCR(USB) 을 거쳐 Dynamixel X430 서보(XL430 · XC430 · XM430)를 움직이는 코드입니다.
소유자가 PC 에서 확인한 `XL430_robot_base.py`(지금 `legacy/` 에 그대로 있음)를 나눠서, 관절 17개(v22: 다리 12 · 머리 크랭크 1 · 팔 흔들기 2 · 팔꿈치 2, 모두 XL430-W250)를 같은 코드로 다룰 수 있게 했습니다.

- **이 코드는 걷기 제어기가 아닙니다.** 관절 각을 읽고, 목표 각을 안전하게 보내는 아래층입니다. 걷기는 나중에 정책(강화학습)이 이 위에서 돕니다(8절).
- **이 머신(DGX_1)에는 로봇이 없어서, 실제 서보로는 한 번도 안 돌렸습니다.** 시험은 가짜 서보(10절)로만 했습니다.

## 1. 구조

| 파일 | 하는 일 |
| --- | --- |
| `kitoru_hw/control_table.py` | X430 컨트롤 테이블 주소 · 단위 · 모델 번호(XL430-W250 1060, XC430-W240 1080, XM430-W350 1020) |
| `kitoru_hw/dxl_bus.py` | 직렬 포트 하나. 한 번에 여러 서보 읽기(Sync Read) · 쓰기(Sync Write), 통신 오류 · 연결 끊김 처리, 브로드캐스트 토크 끄기, ID 스캔 |
| `kitoru_hw/joints.py` | 관절 표(YAML) 읽기, 각도 ↔ tick 변환, 영점 오프셋을 YAML 에 다시 쓰기 |
| `kitoru_hw/safety.py` | 한계로 자르기, 짝 관절 제한, 넘어짐 감지 → PWM 낮추기, 저전압 정지, 온도 감시 |
| `kitoru_hw/robot.py` | 관절 이름 · 라디안으로 쓰는 로봇 전체. 토크 켜기 전 점검(원본과 같음), 비상정지 |
| `kitoru_hw/policy_io.py` | 정책 연결 자리: 관측(관절 각 · 속도 · IMU) 읽기, 목표 각 쓰기, 서보 읽기 · IMU 읽기 시간 기록 |
| `kitoru_hw/opencr_imu.py` | OpenCR 보드 IMU 를 가상 ID 200 으로 읽어 몸통 기준 중력 방향 · 각속도로 바꿈(3.1절) |
| `firmware/opencr_bridge_imu/` | OpenCR 펌웨어: 서보 패킷은 그대로 넘기고, ID 200 만 IMU 값으로 직접 답함(3.1절) |
| `kitoru_hw/timing.py` | 제어 주기 계산식 |
| `config/joints_v20.yaml` | v22 관절 17개(파일 이름만 v20): 이름 · ID · 모델 · 단자 · 방향 · 영점 · 한계. 순서 = 정책 순서 |
| `config/bench_legacy.yaml` | 원본 시험대와 똑같은 설정(XL430 ID 6 · 7 · 12) |
| `tools/read_demo.py` | 읽기만 / `--demo`(약 5° 움직였다 돌아옴) / `--rate`(읽기 속도 재기). 원본 기능 그대로 |
| `tools/scan_ids.py` | 브로드캐스트 ping 으로 버스의 서보를 모두 찾고 YAML 과 대조 |
| `tools/record_zero.py` | 영점 자세에서 현재 값을 읽어 `zero_offset` 을 YAML 에 저장 |
| `tools/range_check.py` | 한 관절씩 느린 속도 · 낮은 PWM 으로 범위 확인 |
| `tools/cmd_latency.py` | 한 관절의 명령 지연(목표 쓰기 → 서보가 움직이기 시작) 재기: 3° 작은 걸음을 여러 번, Return Delay Time · Status Return Level 도 읽어 출력(8절) |
| `tools/bus_timing.py` | 통신 속도별 제어 주기 표 출력(하드웨어 필요 없음) |
| `tools/imu_check.py` | IMU 펌웨어 확인: PING 200, 몸통 · 칩 축 값 실시간 출력, 서보 읽기 · IMU 읽기 시간(토크는 안 건드림) |
| `tools/imu_level.py` | IMU 수평 영점 보정: 몸통을 수평으로 잡고 중력 방향을 재서 `imu.r_level` 저장, 장착 기울기 경고(3.1절, 토크는 안 건드림) |
| `legacy/XL430_robot_base.py` | 원본(내용 그대로) |
| `tests/` | 가짜 서보로 도는 pytest |

## 2. 설치와 실행

필요한 것은 `dynamixel-sdk` 와 `pyyaml` 뿐입니다(`requirements.txt`). Python 3.8 이상에서 돌게 썼습니다(문법만 확인, 실제로는 3.12 에서 시험).

**PC (Windows · Linux)**

```bash
cd robot
python -m pip install -r requirements.txt
python tools/read_demo.py --port COM3                    # 원본과 같은 시험대(ID 6, 7, 12), 읽기만
python tools/read_demo.py --port COM3 --demo             # 원본 --demo 와 같음
python tools/scan_ids.py --port /dev/ttyACM0             # Linux
```

**Jetson Nano 2GB**

- JetPack 4.6 은 Ubuntu 18.04 이고 기본 Python 이 3.6 이라 이 코드가 안 돕니다. 둘 중 하나로 3.8 이상을 씁니다.
  - `uv python install 3.12` 뒤에 `uv venv --python 3.12` [확인 필요: Jetson(aarch64, glibc 2.27)에서 uv 의 Python 이 도는지]
  - 또는 `sudo apt install python3.8 python3.8-venv` 뒤에 `python3.8 -m venv .venv`
- 그다음은 PC 와 같습니다: `pip install -r requirements.txt`, `python tools/scan_ids.py --port /dev/kitoru_opencr`.
- 포트 이름과 권한은 4절에서 정합니다.

모든 도구는 `--config`(기본 `config/joints_v20.yaml`, `read_demo.py` 만 기본이 `config/bench_legacy.yaml`), `--port`, `--baud`, `--joints R_knee,L_knee` 를 받습니다.

## 3. OpenCR 을 USB-다이나믹셀 다리로 쓰는 조건

원본이 이미 이 방식으로 PC 에서 돌았습니다. 지금 OpenCR 에 올라간 펌웨어를 바꾸지 않으면 Jetson 에 꽂아도 똑같이 돕니다.

- **원본이 도는 방식**
  - PC 는 OpenCR 을 USB 가상 직렬 포트(Windows `COM3`, Linux `/dev/ttyACM0`)로 봅니다.
  - PC 의 dynamixel-sdk 가 Protocol 2.0 패킷을 그 포트로 보냅니다.
  - OpenCR 의 펌웨어가 그 바이트를 Dynamixel 단자(TTL · RS-485)로 그대로 넘기고, 답을 다시 USB 로 돌려줍니다. OpenCR 자신은 서보를 제어하지 않습니다.
- **펌웨어:** OpenCR Arduino 예제의 USB-다이나믹셀 다리 스케치(`usb_to_dxl`)로 봅니다 [확인 필요: 지금 보드에 올라간 것이 그 예제인지, 아니면 TurtleBot3 펌웨어인지]. TurtleBot3 펌웨어는 자기 프로토콜로 바퀴를 직접 제어해서 이 코드와 안 맞을 수 있습니다 [확인 필요].
- **통신 속도:** PC 에서 포트를 1 Mbps 로 열면 다리 스케치가 Dynamixel 쪽도 1 Mbps 로 맞추는 것으로 봅니다 [확인 필요: 다리 스케치가 2 · 4 Mbps 도 넘기는지]. 서보의 Baud Rate(8) 와 YAML `baud` 가 같아야 합니다.
- **서보 전원은 USB 에서 안 나옵니다.** OpenCR 입력(5–24 V 배터리 · SMPS)에 12 V 를 넣고 보드 전원 스위치를 켜야 합니다.
  - USB 5 V 로는 XL430 최저 전압(6 V 쪽) 아래라 서보가 안 돕니다.
  - 공식 문서에는 「서보 전원이 어디서 오는지」 문장이 없습니다 [확인 필요].
  - OpenCR 입력 퓨즈는 10 A(LittleFuse 0453010, 공식 문서)입니다. 넘어질 때 순간 14.5 A(시뮬, `HIPROLL_STUDY`)가 이 퓨즈에 걸리는지는 [확인 필요].
- **TTL 단자 셋:** 공식 문서에 Dynamixel 포트는 `Serial3` 하나로 나옵니다. 그래서 TTL1(오른다리) · TTL2(왼다리) · TTL3(팔 + 머리)는 한 버스에 나란히 붙은 것으로 보고, YAML 의 `connector` 는 배선 이름으로만 씁니다 [확인 필요: 「나란히 붙는다」는 문장은 문서에 없음]. 그래서 **ID 17개는 모두 달라야 합니다.**
- **IMU:** OpenCR 보드의 ICM-20648 을 쓰려면 `usb_to_dxl` 대신 `firmware/opencr_bridge_imu` 를 올립니다(3.1절, 소유자 결정 2026-11-28 「A. OpenCR 펌웨어」). 안 되면 Jetson I2C 에 따로 붙인 IMU 가 대비책(B)입니다.

### 3.1 IMU 펌웨어 `firmware/opencr_bridge_imu`

**하는 일:** OpenCR 이 지금처럼 서보 패킷을 그대로 넘기면서, **ID 200 앞으로 온 패킷만 버스에 안 보내고 직접 답합니다.** 예: Jetson 이 `READ ID 200, 32 번지, 64 바이트` 를 보내면 OpenCR 이 USB 로 IMU 한 표본(시각 · 쿼터니언 · 중력 방향 · 각속도 · 가속도)을 돌려줍니다. 서보 버스에는 아무것도 안 나갑니다.

- **무엇이 아닌가:** OpenCR 이 서보를 제어하는 것이 아닙니다. 서보 패킷은 앞 5 바이트(`FF FF FD 00 ID`)만 보고 바로 넘깁니다. 브로드캐스트(ID 254, 비상정지 토크 끄기)는 붙잡지 않습니다. 앞머리가 반쯤 온 채 300 µs 멈추면 잡아 둔 바이트도 그대로 넘깁니다.
- **읽는 법은 따로 READ 입니다.** 서보 Sync Read 목록에 200 을 넣지 마세요. 펌웨어가 Sync Read · Bulk Read · 브로드캐스트 PING 에는 답하지 않습니다.
  - 이유: Sync Read 는 모든 ID 가 같은 번지 · 길이를 읽고(서보 126 번지 10 바이트 창에 IMU 가 안 들어감), SDK 가 목록 순서대로만 답을 받으며, 서보가 앞 ID 의 답을 기다리는지 모릅니다 [확인 필요].
  - 그래서 `scan_ids.py` 에도 ID 200 은 안 나옵니다.
  - 값: 한 주기에 USB 왕복 한 번이 더 듭니다(약 1–2 ms [추정], 50 Hz 한 주기 20 ms 안).
- **IMU 갱신:** ROBOTIS `IMU` 라이브러리(`cIMU`, ICM-20648, 200 Hz)로 칩 값을 읽습니다. 양쪽 포트에 기다리는 바이트가 없을 때만 갱신하고, 2 ms 넘게 밀리면 그냥 갱신합니다. 갱신 한 번이 막는 시간은 `imu_update_max_us` 로 보입니다.
- **자세 필터는 펌웨어가 따로 돌립니다.** 같은 Madgwick 클래스 · 같은 이득(beta 0.1)이지만, 자이로 영점이 끝난 뒤 첫 가속도 값으로 시작 자세를 잡습니다.
  - 이유: `cIMU` 안의 필터는 (1, 0, 0, 0)(칩 z 가 위)에서 시작합니다. 키토루는 보드를 세워 달아서 실제와 90° 어긋나고, PC 에서 같은 코드로 재 보니 5° 안에 들기까지 **23.5 초**(200 Hz), 180° 어긋나면 2 분 안에 못 돌아왔습니다.
  - 첫 가속도로 시작하면 가만히 둔 10 초 동안 중력 방향 오차가 0.25° 이하였습니다(PC 측정, 자이로 0).
- **전원을 켠 뒤 약 3 초 가만히 둡니다.** `IMU.begin()` 이 자이로 영점(512 표본, 최대 5 초)을 재는 동안 다리도 답하지 않습니다. USB 포트를 열 때 보드가 다시 시작하는지는 [확인 필요]입니다(그렇다면 프로그램을 띄울 때마다 3 초).
- **라이브러리 값의 성질:** 자이로는 영점을 빼고 3 표본 이동 평균을 낸 뒤 ±3 LSB(±0.18 °/s)를 0 으로 자른 값입니다. 이동 평균(200 Hz 에서 평균 약 5 ms)과 칩 저역 필터(51 Hz)로 자이로가 몇 ms 늦습니다 [추정]. 학습 때 흔든 지연 10–30 ms 안이지만 시뮬과 다른 점으로 남습니다. 지자기는 없어서 쿼터니언의 yaw 는 흐릅니다(정책은 중력 방향 · 각속도만 씀).
- **걷기 방향 유지(yaw 바깥 고리, `config/joints_v20.yaml` `duty: yaw_hold_*`)에 쓸 방향값** (kitoru-rl c4642fc, `deploy/walk_res_sl2_hh_s0/DEPLOY.md` 6-1절 [시뮬 실측]):
  - 몸통 z 축 각속도만 적분하면 걸을 때 롤 · 피치가 흔들려서 600 초에 83° 틀어집니다. 중력으로 기울기를 보정한 yaw 를 씁니다. 펌웨어 Madgwick 쿼터니언의 yaw(`read()["quat"]`)나, 오일러 yaw 변화율을 적분한 값입니다.
  - 고리(이득 1.0, ±0.3 rad/s)는 지연 20 · 60 ms, 잡음 0.2 rad/s, 치우침 ±0.03 rad/s 에서도 넘어짐 0 입니다.
  - 그래도 방향 오차는 자이로 치우침만큼 쌓입니다. 0.01 rad/s 면 1초에 0.57°, 0.03 rad/s 면 1초에 1.7° 입니다. 서 있을 때 평균을 빼도 절반만 줄어듭니다.
  - 몇 분 넘게 방향을 지키려면 외부 기준이 필요합니다. 추천은 머리 카메라 영상으로 방향을 잡는 것입니다(이미 달린 부품). 지자기 센서는 따로 사야 하고, 서보 17개와 배터리 옆이라 실내에서 흐트러지기 쉽습니다 [추정].
- **머리 카메라 노출 (소유자 11-29 「A 머리 카메라」, kitoru-rl DEPLOY.md 6-2절):**
  - 걸을 때 머리는 롤(좌우 기울기)이 크게 흔들립니다. 0.3 m/s 에서 표준편차 6.6–7.0°, 각속도 RMS 0.95 rad/s 이고 영상 번짐의 약 90 % 가 롤에서 옵니다. 피치는 1.2° 뿐이라 끄덕임 서보로 붙잡지 않습니다. 정책 밖 되먹임은 오히려 피치를 1.1–2.3배 키우고 넘어짐을 만들었습니다 [시뮬 실측].
  - 카메라는 라즈베리 파이 카메라 v2(IMX219, 롤링 셔터)입니다. Jetson `nvarguscamerasrc` 에서 노출을 **8.33 ms(1/120 s) 로 고정**합니다: `sensor-mode` 를 1280×720(60 또는 120 fps), `exposuretimerange="8333000 8333000"`, 이득은 `gainrange` 로 엽니다 [확인 필요: 실물에서 속성 이름 · 밝기].
    - 8.33 ms 를 고른 까닭: 한국 전등은 60 Hz 라 120 Hz 로 깜빡이는데, 1/120 s 의 정수배 노출이면 화면에 띠가 안 생깁니다. 10 ms 보다 짧아서 번짐 조건도 맞습니다.
    - 롤은 광축 둘레 회전이라 번짐이 가운데 0, 가장자리로 갈수록 큽니다: 화면 가장자리(가운데에서 640 px)에서 RMS 약 5 px, p99 약 11 px 입니다 [계산: 0.95 rad/s · p99 2.0 rad/s × 8.33 ms × 640 px]. 피치 · yaw 번짐은 약 3 px 입니다.
  - 롤링 셔터 기울어짐은 롤 각속도 × 한 화면 읽는 시간입니다. 720p 모드는 8–16 ms 라 약 0.5–0.9° 이고, 1080p30 은 33 ms 까지 걸려 약 1.8° 입니다. 그래서 720p 모드를 씁니다.
  - 실내가 어두우면 이득이 올라 잡음이 늘어납니다. 그래도 노출은 늘리지 말고 이득과 조명으로 맞춥니다. 롤 · yaw 기울기는 IMU 값으로 영상을 돌려 바로잡습니다(소프트웨어 몫).

**가상 ID 200 의 control table** (리틀 엔디언, `bridge_core.h`)

| 번지 | 크기 | 이름 | 읽기/쓰기 | 뜻 · 단위 |
| --- | --- | --- | --- | --- |
| 0 | 2 | MODEL_NUMBER | R | `0x4B49`(19273). ROBOTIS 모델 번호가 아님 |
| 6 | 1 | FIRMWARE_VERSION | R | 1 |
| 7 | 1 | ID | R | 200(펌웨어 `VIRTUAL_ID`, 컴파일 때 정함) |
| 8 | 1 | TABLE_VERSION | R | 1 |
| 10 | 2 | IMU_RATE_HZ | R | 200 |
| 12 | 2 | GYRO_FS_DPS | R | 2000(칩 설정 ±2000 °/s) |
| 14 | 1 | ACC_FS_G | R | 2(칩 설정 ±2 g) |
| **32** | 4 | TIMESTAMP_US | R | 표본을 잰 `micros()`. 약 71.6 분마다 0 으로 돌아감 |
| 36 | 4 | SAMPLE_COUNT | R | 표본마다 +1. 두 번 같으면 새 값이 아님 |
| 40 | 1 | STATUS | R | bit0 IMU 찾음, bit1 자이로 영점 끝, bit2 자세 필터 시작됨 |
| 44 | 16 | QUAT_W..Z | R | float32 ×4, 펌웨어 Madgwick 쿼터니언(칩 축 → 세계, yaw 흐름) |
| 60 | 12 | GRAVITY_X..Z | R | float32 ×3, 칩 축 중력 방향 단위벡터. **아래를 가리킴**(칩 z 가 위면 (0, 0, −1)) |
| 72 | 12 | GYRO_X..Z | R | float32 ×3, 칩 축 각속도 rad/s |
| 84 | 12 | ACC_X..Z | R | float32 ×3, 칩 축 가속도 m/s². 가만히 있으면 **위쪽**으로 +9.8 |
| 100 | 4 | LOOP_MAX_US | R | `loop()` 한 바퀴 최장 시간(중계가 멈춘 최장 시간) |
| 104 | 4 | IMU_UPDATE_MAX_US | R | IMU 갱신 한 번 최장 시간 |
| 108 | 4 | VIRTUAL_PACKETS | R | ID 200 이 답한 패킷 수 |
| 112 | 4 | HOLD_TIMEOUTS | R | 잡아 둔 앞머리를 시간 초과로 넘긴 횟수 |
| 116 | 1 | RESET_DIAG | W | 1 을 쓰면 100–115 를 0 으로 |
| 117 | 1 | GYRO_CALIBRATE | RW | 1 을 쓰면 자이로 영점을 다시 잼(약 3 초 가만히), 재는 동안 1 |

- 한 표본은 **32 번지부터 64 바이트를 한 번 READ** 합니다(답 75 바이트 안팎).
- 답하는 명령: PING, READ, WRITE(116 · 117 만, 나머지는 Access Error 0x07). 표 밖 READ 는 Data Range Error 0x04, CRC 가 틀리면 CRC Error 0x03, 그 밖의 명령은 Instruction Error 0x02.
- 값은 float32 라 바이트 스터핑이 실제로 생깁니다(예: 1.984 rad/s 의 바이트가 `FF FF FD 3F`). 펌웨어 답도 규격대로 스터핑합니다.
- 가속도 눈금은 칩 설정 ±2 g → 16384 LSB/g 로 펌웨어가 계산합니다 [확인 필요: 실물에서 가만히 놓고 9.8 이 나오는지]. 라이브러리의 `imu.ax` 는 ±8 g 눈금으로 계산해서 4배 작게 나오므로 쓰지 않습니다.

**축(좌표)** — `config/joints_v20.yaml` 의 `imu:`

```
v_몸통 = r_level · r_body_board · r_board_chip · v_칩
r_body_board = [[0, 0, -1], [1, 0, 0], [0, -1, 0]]   # 보드 x → 몸통 +y, 보드 y → 몸통 −z, 보드 z(부품 면) → 몸통 −x
r_board_chip = 단위행렬                                # [확인 필요] 아래 ②③ 에서 정함
r_level      = 단위행렬                                # 수평 영점 보정 결과(아래 「수평 영점 보정」, imu_level.py 가 씀)
```

- `r_body_board` 는 설계 형상(`code_v17/build17.py` `oc_box`, 보드 중심 몸통 좌표 약 (−0.070, 0, 0.280) m)에서 왔습니다. 몸통 축은 MuJoCo `torso` body 와 같은 축(x 앞, z 위)으로 봅니다(MJCF `torso` 에 회전 없음).
- 똑바로 서면 중력은 보드 +y 쪽이라 `gravity_b` ≈ (0, 0, −1) 이어야 합니다. 정책 `meas_gravity_b` 와 같은 뜻입니다.
- det 가 −1 인 행렬(거울)이나 직교가 아닌 행렬은 `OpenCRImu` 가 거부합니다.

**펌웨어 올리기** (OpenCR 보드 패키지 1.5.3 으로 컴파일 확인. 컴파일러가 x86 용이라 Jetson 이 아니라 PC 에서 올립니다)

- Arduino IDE: 환경설정 「추가 보드 관리자 URL」에 `https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR/master/arduino/opencr_release/package_opencr_index.json` → 보드 관리자에서 OpenCR 설치 → 보드 「OpenCR Board」, 포트 선택 → `firmware/opencr_bridge_imu/opencr_bridge_imu.ino` 를 열고 업로드.
- arduino-cli:

  ```bash
  arduino-cli core update-index --additional-urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR/master/arduino/opencr_release/package_opencr_index.json
  arduino-cli core install OpenCR:OpenCR --additional-urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR/master/arduino/opencr_release/package_opencr_index.json
  arduino-cli compile --fqbn OpenCR:OpenCR:OpenCR robot/firmware/opencr_bridge_imu
  arduino-cli upload  --fqbn OpenCR:OpenCR:OpenCR -p /dev/ttyACM0 robot/firmware/opencr_bridge_imu   # Windows 는 -p COM3
  ```

- 올리기가 안 되면 OpenCR 을 부트로더로 띄운 뒤 다시 합니다(PUSH SW2 를 누른 채 RESET) [확인 필요: ROBOTIS e-manual 「OpenCR Arduino IDE」 절]. Linux 는 e-manual 의 udev 규칙도 필요할 수 있습니다 [확인 필요].
- 원래대로 돌리려면 예제 `10. Etc/usb_to_dxl` 을 다시 올립니다.

**실물 첫 확인 순서** — 서보 토크는 끈 채로 합니다. `imu_check.py` 는 토크 레지스터를 건드리지 않고, `arm()` 을 부르지 않습니다. 비상정지(전원 스위치)는 손이 닿는 곳에 둡니다(6절).

0. 펌웨어를 올리고 전원을 켠 뒤 **3 초 가만히** 둡니다. 서보 전원 없이 USB 만으로 ①–③ 을 해도 됩니다(`--no-servos`).
1. **PING 200:** `python tools/imu_check.py --port /dev/kitoru_opencr --no-servos --seconds 0`. `ID 200: OpenCR IMU firmware 1` 이 나와야 합니다. 「Is robot/firmware/opencr_bridge_imu on the OpenCR?」가 나오면 펌웨어가 안 올라간 것입니다.
2. **중력 축 부호:** `--no-servos --seconds 60` 으로 띄우고 값을 봅니다. 축 판정은 필터를 거치지 않는 `a_chip`(가속도 방향, **위**를 가리킴)으로 하고, `g_chip`(필터, 아래를 가리킴)은 그 반대가 되는지만 봅니다.
   - 보드만 책상에 부품 면을 위로 놓으면 `a_chip` ≈ (0, 0, +1), `g_chip` ≈ (0, 0, −1) 이어야 합니다(칩 z = 보드 z 인지).
   - 몸통에 단 채 똑바로 세우면 `g_body` ≈ (0, 0, −1).
   - 앞으로 숙이면 `g_body` x 가 + 로, `pitch` 가 + 로. 오른쪽으로 기울이면 `g_body` y 가 − 로, `roll` 이 + 로.
   - 다르면 `a_chip` 이 어느 축으로 움직였는지 보고 `r_board_chip` 을 고칩니다(열 = 칩 축을 보드 좌표로 쓴 것).
3. **각속도 축:** 똑바로 든 채 손으로 돌립니다. 위에서 볼 때 반시계(왼쪽으로 돌기)면 `w_body` z 가 +, 앞으로 숙이는 동안 y 가 +, 오른쪽으로 기우는 동안 x 가 + 이어야 합니다(오른손 법칙). 중력 축을 고친 행렬로 각속도도 맞아야 합니다. 안 맞으면 칩 축이 왼손계라는 뜻이니 멈추고 알려 주세요.
4. **서보 중계 지연 전 · 후:** 서보 전원을 켜고(토크는 끈 채) 같은 포트에서 잽니다.
   - 전: `usb_to_dxl` 을 올린 상태에서 `python tools/read_demo.py --config config/joints_v20.yaml --rate 500`.
   - 후: 이 펌웨어로 바꾸고 같은 명령, 그리고 `python tools/imu_check.py --timing 500 --seconds 0`.
   - 서보 읽기 ms 가 거의 같아야 하고, `loop_max_us` 가 수십 µs 대여야 합니다 [추정]. IMU 읽기 ms 가 한 주기 시간에 더해집니다.

**수평 영점 보정** (`tools/imu_level.py`)

몸통이 수평일 때 `gravity_b` 가 (0, 0, −1) 이 되도록, 보드가 살짝 기울어 달린 만큼을 `imu.r_level` 로 되돌립니다. 정책이 가장 먼저 무너지는 시뮬-실물 차이가 이 중력 방향 치우침입니다.

- **언제:** OpenCR 을 몸통에 단 뒤(위 ②③ 으로 `r_board_chip` 을 정한 다음) 한 번, 그리고 보드를 떼었다 다시 달 때마다.
- **어떻게:** 몸통을 수평으로 잡고(전장 선반 윗면이나 골반 판에 수평계) 가만히 둔 채 `python tools/imu_level.py --port /dev/kitoru_opencr --save`. 약 2 초(50 Hz 100 표본) 평균하고, 그동안 움직이면(각속도 0.05 rad/s 초과, 또는 표본이 평균에서 1° 넘게 벌어짐) 저장하지 않습니다. 토크는 건드리지 않습니다(`--no-servos` 로 서보 전원 없이도 됨).
- 재는 값은 지금 `r_level` 을 빼고 `r_body_board · r_board_chip` 만 거친 중력이라, 다시 돌려도 같은 `r_level` 이 나옵니다. YAML 은 `r_level:` 아래 세 줄만 고쳐 씁니다(첫 줄 끝에 날짜 · 기울기 메모).
- **3° 규칙 (11-30, 5° → 3°):** 장착 기울기 3° 이하면 그대로, 3–15° 면 저장은 하되 보드를 다시 달아 3° 안으로 맞추라고 경고, 15° 넘으면 저장을 거부합니다(`r_board_chip` 이 틀렸거나 몸통이 수평이 아님). 근거 [시뮬 실측]: 걷기 기본 정책(symact s0)은 중력 방향이 고정 2.9° 치우치면 속도 오차 ×1.08, 5° 면 ×1.22–1.28(넘어짐 0–0.2 %, kitoru-rl c431abb DEPLOY.md 6-6절), 일어나기는 약 7° 98 %, 약 14° 59–60 %(f5c7c29).
- **보정 정확도:** `r_level` 로 장착 기울기는 지워지지만, 보정할 때 몸통을 수평으로 잡은 오차는 그대로 남습니다. 수평계로 1° 안에 맞춘 뒤 돌립니다.
- **잡음:** IMU 잡음이 시뮬의 2배면 걷기 속도 오차 +20 % · 배터리 +7–9 % 입니다. 보드는 폼 없이 나사로 단단히 고정합니다.
- **다음 약점은 관측 잡음:** 시뮬 기준 잡음 4배에서 일어나기는 99 % 지만 끝까지 서 있기는 69–70 % 입니다. IMU 보드는 단단히 고정하고 스펀지 · 폼을 끼우지 마세요.

**Jetson 쪽 코드**

```python
from kitoru_hw.opencr_imu import OpenCRImu
with Robot(config) as robot:                       # 포트는 서보와 같이 한 번만 엽니다
    imu = OpenCRImu.from_config(robot.buses["opencr"], config.imu).open()   # PING 200 + 상태 확인
    io = PolicyIO(robot, imu=imu)
    obs = io.observe()     # obs["imu"]["gravity_b"], obs["imu"]["ang_vel_b"], obs["timing"]
    print(io.timing.summary())   # 서보 읽기 · IMU 읽기 시간 평균 · 최대(ms)
```

- `read()` 키: `gravity_b`(몸통 중력 방향, 단위벡터) · `ang_vel_b`(rad/s) · `acc_b`(m/s²) · `quat`(몸통 w,x,y,z) · `gyro`(= `ang_vel_b`) · `roll_pitch`(rad, `safety.tilt_deg` 용) · `stale` · `read_s` · `gravity_chip` · `gyro_chip` · `acc_chip`.
- `open()` 은 「자이로 영점 끝 + 자세 필터 시작 + 필터 중력과 가속도 방향의 차이 0.1(약 5.7°) 이하」가 될 때까지 최대 3 초 기다리고, 안 되면 「가만히 두고 다시」 오류를 냅니다. 준비가 안 된 상태(STATUS bit1 · bit2)면 `read()` 도 거부합니다(`calibrate_gyro()` 로 영점을 다시 잴 수 있음).
- 정책 학습 때 지연 10–30 ms 를 흔들었습니다. 실물 지연(표본 시각 → 정책 입력)은 `timestamp_us` 와 `read_s` 로 잴 수 있습니다.

## 4. Jetson: 고정 포트 이름과 권한

1. OpenCR 을 꽂고 번호를 확인합니다: `udevadm info -a -n /dev/ttyACM0 | grep -E 'idVendor|idProduct|serial'`. OpenCR 은 보통 `0483:5740` 입니다 [확인 필요: 위 명령으로].
2. `/etc/udev/rules.d/99-kitoru-opencr.rules` 에 한 줄을 씁니다.

   ```
   SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", SYMLINK+="kitoru_opencr", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
   ```

   - `ID_MM_DEVICE_IGNORE` 는 ModemManager 가 `ttyACM` 을 모뎀으로 잡고 바이트를 보내는 것을 막습니다.
   - 같은 VID:PID 장치가 둘이면 `ATTRS{serial}=="…"` 를 더합니다.
3. `sudo udevadm control --reload-rules && sudo udevadm trigger` 를 실행하고 다시 꽂습니다. `ls -l /dev/kitoru_opencr` 로 확인합니다.
4. 권한: `sudo usermod -aG dialout $USER` 뒤에 다시 로그인합니다.
5. YAML `buses.opencr.port` 를 `/dev/kitoru_opencr` 로 바꾸거나, 도구에 `--port /dev/kitoru_opencr` 를 줍니다.

참고: U2D2(FTDI, `/dev/ttyUSB0`)로 바꾸면 `/sys/bus/usb-serial/devices/ttyUSB0/latency_timer` 를 16 → 1 로 낮춰야 빠릅니다. OpenCR(`ttyACM`)에는 이 값이 없습니다.

## 5. 통신 속도와 제어 주기

한 주기는 「모든 관절 상태를 한 번에 읽기(Sync Read, 126–135 번지 10 바이트: 부하 · 속도 · 위치)」와 「목표 각을 한 번에 쓰기(Sync Write, Goal Position 4 바이트)」입니다.

**계산 근거 (`kitoru_hw/timing.py`)**

- Protocol 2.0 패킷 크기:
  - 읽기 요청: 14 + n 바이트
  - 서보마다 답: 11 + 10 바이트
  - 쓰기: 14 + n × (1 + 4) 바이트
- 한 바이트는 선 위에서 10 bit(8N1)입니다.
- 서보는 답하기 전에 Return Delay Time(9) 만큼 기다립니다. 공장값은 250 × 2 µs = 500 µs 입니다.
- 예: 서보 15개, 1 Mbps → (14 + 15) + 15 × 21 + (14 + 75) = 433 바이트 = 4.33 ms. 아래 표도 15개 기준입니다(지금 17개면 (14 + 17) + 17 × 21 + (14 + 85) = 487 바이트 = 4.87 ms).

**`python tools/bus_timing.py` 결과** (한 주기 시간과 그때 가능한 최대 주파수)

| 경우 | 서보 수 | 1 Mbps | 2 Mbps | 4 Mbps |
| --- | --- | --- | --- | --- |
| 선 위 시간만, Return Delay 0 | 15 | 4.33 ms · 231 Hz | 2.17 ms · 462 Hz | 1.08 ms · 924 Hz |
| Return Delay 공장값(500 µs) | 15 | 11.83 ms · 85 Hz | 9.66 ms · 103 Hz | 8.58 ms · 117 Hz |
| Return Delay 0 + USB 2 ms + 컴퓨터 0.1 ms/서보 [추정] | 15 | 7.83 ms · **128 Hz** | 5.67 ms · **177 Hz** | 4.58 ms · **218 Hz** |
| 선 위 시간만, Return Delay 0 | 17 | 4.87 ms · 205 Hz | 2.44 ms · 411 Hz | 1.22 ms · 821 Hz |
| Return Delay 공장값(500 µs) | 17 | 13.37 ms · 75 Hz | 10.94 ms · 91 Hz | 9.72 ms · 103 Hz |
| Return Delay 0 + USB 2 ms + 컴퓨터 0.1 ms/서보 [추정] | 17 | 8.57 ms · **117 Hz** | 6.13 ms · **163 Hz** | 4.92 ms · **203 Hz** |

**이 표가 말하는 것**

- **Return Delay Time 을 0 으로 바꾸는 것이 통신 속도를 올리는 것보다 먼저입니다.**
  - 공장값이면 서보 15개에서 기다림만 7.5 ms 라, 4 Mbps 로 올려도 117 Hz 에서 막힙니다.
  - Return Delay Time 은 EEPROM 이라 토크를 끈 채 서보마다 한 번 씁니다. 방법은 아래 코드 또는 Dynamixel Wizard 입니다.
- **USB 2 ms 와 컴퓨터 0.1 ms/서보는 추정입니다.**
  - USB full-speed 는 1 ms 단위로 오갑니다.
  - Jetson Nano 에서 Python SDK 가 답을 푸는 시간은 재 본 적이 없습니다.
  - 실물에서는 `python tools/read_demo.py --rate 500` 으로 읽기만 잰 값을 이 표와 맞춰 보세요.
- **전압 · 온도 · 오류 읽기(144–146, 70 번지)는 따로 두 패킷입니다.** 한 주기마다 읽지 말고 5–10 Hz 로 읽으세요.
- **Fast Sync Read**(답을 한 패킷으로 묶음)를 쓰면 1 Mbps 에서 약 146 Hz(15개)까지 더 갑니다. SDK 4.1 에는 있지만, X430 e-manual 에서는 지원 펌웨어 버전을 못 찾았습니다 [확인 필요]. 지금 코드는 일반 Sync Read 만 씁니다.
- **4.5 Mbps 는 못 씁니다.** 서보는 지원하지만, dynamixel-sdk 의 포트 설정 목록에 없습니다.

**추천**

- 처음에는 1 Mbps(원본 확인값) + Return Delay 0 으로 시작합니다. 약 120 Hz [추정]라 정책 50 Hz 에는 충분합니다.
- 시뮬의 피드백 걷기 제어기(200 Hz)를 그대로 돌리려면 4 Mbps 가 필요하고, 그것도 빠듯합니다. 이때 서보 Baud Rate(8) 를 모두 바꾸고 OpenCR 다리가 그 속도를 넘기는지 확인해야 합니다 [확인 필요].

```python
# Return Delay Time 을 0 으로 (토크 끈 상태에서, 한 번만)
from kitoru_hw.dxl_bus import DxlBus
with DxlBus("/dev/kitoru_opencr", 1_000_000, {"R_knee": (4, "XM430-W350")}) as bus:
    bus.write("R_knee", "RETURN_DELAY_TIME", 0)
```

## 6. 처음 켤 때 안전 순서

비상정지는 「배터리 커넥터 뽑기 · OpenCR 전원 스위치」입니다. 손이 닿는 곳에 둡니다. 소프트웨어 비상정지(`Robot.emergency_stop()`, ID 254 로 토크 끄기 한 패킷)는 그다음입니다.

- **물리 비상정지(전원 스위치)가 토크를 끄는 유일한 보장입니다.**
  - USB 가 빠지거나 프로그램이 죽으면, 소프트웨어는 토크를 끌 수 없습니다.
  - Bus Watchdog(7절)은 움직임을 멈출 뿐이고, 토크를 끈다고는 e-manual 에 적혀 있지 않습니다.
- **YAML 의 `calibrated: false` 관절은 토크를 켜지 않습니다**(`arm()` · `range_check.py` 거부). 지금 v20 YAML 은 모두 false 입니다. 아래 1–4 단계를 마친 관절만 사람이 손으로 `calibrated: true` 로 바꿉니다.

0. **조립 전: 서보를 가운데(2048)에 두고, 관절을 영점 자세로 놓은 채 혼을 끼웁니다** (소유자 11-30 물음 「한쪽 끝으로 돌려 두고 조립해야 하나」 → 아님).
   - 서보 하나만 꽂고 Dynamixel Wizard 에서 토크를 켜 Goal Position 2048 로 보낸 뒤 토크를 끕니다. XL430 은 혼 표시와 케이스 표시가 맞으면 2048 입니다 [확인 필요: 실물].
   - 관절을 영점 자세(MuJoCo 관절 0: 다리 곧게, 무릎 0, 발 평평, 팔 아래, 머리 정면)에 맞추고 혼 · 브래킷을 나사로 겁니다.
   - 이유: 서보는 한 바퀴(0–4095)만 셉니다. 가운데에서 시작하면 관절 범위(가장 넓은 팔꿈치 ±130°, 고관절 피치 −117 / +114°)가 양쪽 ±180° 안에 들어 0 / 4095 경계를 넘지 않습니다. 한쪽 끝에 두고 끼우면 범위가 경계를 넘어 4단계 `record_zero.py --save` 가 「limits leave 0..4095」로 거부하고, 혼을 다시 끼워야 합니다.
   - 몇 도 어긋나는 것은 괜찮습니다. 4단계가 영점 오프셋으로 기록합니다(30° 넘으면 혼을 한 톱니 옮김).
1. **서보 하나씩 ID 정하기.**
   - 새 X430 서보는 ID 1, 57600 bps 로 옵니다.
   - 하나만 꽂고 `python tools/scan_ids.py --bauds 57600,1000000` 으로 찾습니다.
   - Dynamixel Wizard 로 ID · Baud Rate(1 Mbps) · Return Delay Time(0) 을 씁니다.
   - 같은 때 Max Voltage Limit(32)도 봅니다. XL430 공장값 14.0 V 는 만충 12.6 V 보다 높아서 괜찮습니다.
2. **버스 전체 확인.** 모두 꽂고 `python tools/scan_ids.py` 를 돌려 YAML 과 「matches the YAML」인지 봅니다. 모델이 다르면 `MODEL?` 이 뜹니다.
3. **토크 끈 채 읽기.**
   - `python tools/read_demo.py --config config/joints_v20.yaml` 를 돌립니다.
   - 관절을 손으로 + 쪽(MuJoCo 와 같은 방향)으로 돌려, 값이 커지는지 봅니다.
   - 반대면 그 관절 `direction: -1` 로 바꿉니다.
4. **영점 기록.**
   - 로봇을 영점 자세(MuJoCo 관절 0)로 맞추고 `python tools/record_zero.py` 로 값을 봅니다.
   - 괜찮으면 `--save` 를 붙입니다.
   - `offset > 30 deg` 가 뜨면 혼을 한 칸 옮겨 끼우는 것이 낫습니다.
   - 같이 나오는 `Min/Max Position Limit` 값을 Wizard 로 서보 EEPROM 에 쓰면, 서보 자신도 그 밖으로 안 갑니다(두 번째 울타리).
   - 관절이 움직이는 중이거나(`moving`) 한계가 0..4095 밖이면 `--save` 가 저장을 거부합니다. YAML 은 임시 파일에 쓴 뒤 바꿔치기해서, 도중에 죽어도 반쪽 파일이 남지 않습니다.
   - **그다음 사람이 `calibrated: true` 를 켭니다.** ID(2단계) · 방향(3단계) · 영점(4단계)을 모두 확인한 관절만입니다. 도구는 이 값을 자동으로 켜지 않습니다.
5. **한 관절씩 범위 확인.**
   - 로봇을 거치대에 겁니다. 다른 서보는 힘이 없습니다.
   - `python tools/range_check.py --joint R_knee` 를 돌립니다. 기본값은 Goal PWM 200(23 %), 느린 속도, 2° 씩입니다.
   - 인자 범위: `--step` 0 초과 5° 이하, `--pwm` 1–885, `--profile-velocity` 1–50(0 은 「속도 제한 없음」이라 거부).
   - 멈춘 자리를 목표로 다시 잡은 뒤(`Robot.hold()`) 같은 간격으로 처음 자세에 돌아옵니다.
   - `STOPPED SHORT` 가 나오면 무언가 닿거나 힘이 모자란 것입니다. 그 각을 기록합니다.
   - 범위가 비어 있는 관절(고관절 롤)은 `--lo -5 --hi 5` 처럼 직접 범위를 줍니다. ±30° 를 넘으면 거부합니다. 그 실행에서만 쓰고 YAML 은 안 바꿉니다.
6. **전체 토크 켜기.** 거치대에서 `Robot.arm()` 으로 지금 자세를 잡아 봅니다(`read_demo.py --demo --config config/joints_v20.yaml --joints …` 로 작은 움직임).
7. 그다음에 바닥 · 줄에 매단 상태에서 정책을 돌립니다.

## 7. 안전 규칙 (`safety.py`, 값은 `joints_v20.yaml` 의 `safety:`)

| 규칙 | 하는 일 | 근거 |
| --- | --- | --- |
| 한계로 자르기 | 명령 각을 `soft_limit_rad` 로 자릅니다. 한계가 없으면(`null`) 그 관절은 명령을 거부합니다 | 작업 범위 = kitoru-rl `deploy/getup_t44_s1/DEPLOY.md` 3절, 한계 = `out20/LEG_PRINT_KIT_R.md` 「조립 뒤 범위 확인」 |
| 서보 한계 재검사 | 자른 뒤 tick 이 서보의 Min/Max Position Limit 밖이면 거부합니다(원본과 같음) | 원본 |
| 짝 관절 | `lo ≤ a·q₁ + b·q₂ ≤ hi` 를 넘으면 두 관절을 가장 적게 옮깁니다. 지금 자리(두 고관절 요, ±40°)만 있고 꺼져 있습니다 [확인 필요] | `JOINT_RANGES.md` 2절 |
| 넘어짐 | 몸통 기울기 > 25° 이면 모든 관절 Goal PWM 을 265(30 %)로 한 패킷에. 다시 서면 `reset_fall()` | `BATTERY_6000.md` |
| 저전압 | 서보 전압의 가운데값 < 10.8 V 가 연속 3번이면 토크 끄고 멈춤. 11.1 V 미만은 경고 [추정] | 셀당 3.6 V |
| 온도 | 서보에서 Temperature Limit(31)을 읽어, 한계 − 10 °C 경고 · 한계 − 3 °C 멈춤(XL430: 62 · 69 °C) | e-manual 공장값 XL 72 · XC/XM 80 |
| 하드웨어 오류 | Hardware Error Status(70)가 0 이 아니면 멈춤 | — |
| 연결 끊김 | 직렬 포트 예외, 또는 패킷 3개 연속 분실이면 `DxlDisconnected` | — |
| 한 번에 움직이는 양 | 명령마다 직전 명령에서 `max_step_deg`(기본 5°) 넘게 못 가게 자릅니다 | XM430 무부하 4.5 rad/s × 20 ms(50 Hz) ≈ 5.2°: 서보가 한 주기에 실제로 갈 수 있는 것보다 큰 점프는 버그 |
| Ctrl-C | SDK 호출 도중 끊겨도 포트 잠금(`is_using`)을 풀고, `disarm()` · `emergency_stop()` 첫머리에서도 풉니다. 그래서 `with Robot(...)` 를 나갈 때 토크가 꺼집니다 | — |
| 정지 우선 | 같은 주기에 넘어짐과 정지가 함께 나오면 정지(토크 끄기)를 먼저 합니다. 넘어짐 PWM 쓰기가 실패하면 다음 주기에 다시 씁니다 | — |
| 비상정지 확인 | 브로드캐스트 뒤 서보마다 읽어 보고, 켜져 있으면 한 대씩 다시 끕니다. 그래도 남은 것은 `SafetyStop` 메시지에 붙입니다 | — |
| Bus Watchdog(선택) | `arm(watchdog_ms=100)` 이면 토크를 켠 뒤 서보마다 98 번지(20 ms 단위)를 씁니다. 그 시간 동안 명령 패킷이 안 오면 서보가 움직임을 멈춥니다. `disarm()` 에서 0 으로 되돌립니다(0 은 「발동됨」 상태도 풂). 기본은 끔 | e-manual: 「DYNAMIXEL will stop」, 토크를 끄는지는 안 적힘, 발동 뒤 Goal 값은 읽기 전용 |

- **넘어짐 훅에 Goal PWM 을 쓰는 이유:** 배터리 문서는 「Goal PWM 이나 PWM Limit」입니다. PWM Limit(36)은 EEPROM 이라 토크를 켠 채로는 못 씁니다(e-manual). Goal PWM(100)은 RAM 이고, 위치 모드에서도 출력 PWM 의 마지막 제한으로 쓰입니다(e-manual). 그래서 Goal PWM 으로 정했습니다.
- **SDK 의 응답 기다림:** 서보 하나가 답을 안 하면 SDK 는 약 34 ms(`LATENCY_TIMER = 16` × 2 + 2 ms) 기다린 뒤 실패를 돌려줍니다. 그 주기는 그만큼 늦어집니다.
- 저전압 · 온도에서 「멈춤」은 토크를 끄는 것이라 로봇이 주저앉습니다. 걷는 중 순간 처짐으로 멈추지 않게 연속 3번을 봅니다.
- **Watchdog 을 쓸 때:** 매 주기 읽기나 쓰기가 오가므로 따로 살려 두는 패킷은 필요 없습니다. XM430 문서는 「모든 명령 패킷」이 통신으로 친다고 적었고, XL430 문서는 어떤 패킷이 시계를 되돌리는지 적지 않았습니다 [확인 필요: Sync Write 만으로 XL430 이 살아 있는지].
- 발동하면 Bus Watchdog 이 −1 이 되고 `arm()` 이 거부합니다. `disarm()` 이나 Wizard 로 0 을 쓰면 풀립니다.

## 8. 정책(강화학습) 연결 자리

```python
from kitoru_hw.joints import load_config
from kitoru_hw.robot import Robot
from kitoru_hw.policy_io import PolicyIO

with Robot(load_config("config/joints_v20.yaml")) as robot:
    robot.start_monitor()          # 서보에서 온도 · 전압 한계를 읽음
    robot.arm(profile_velocity=100, profile_acceleration=0, watchdog_ms=100)  # 첫 시험: 100 × 0.229 rpm = 2.4 rad/s 상한, 가속 제한 없음, 100 ms 끊기면 멈춤
    io = PolicyIO(robot, imu=my_imu)
    for step in range(...):
        obs = io.observe()         # {"q": [17], "dq": [17], "imu": {...} 또는 None, "time": …}
        io.act(policy(obs))        # 목표 각 17개, YAML 순서, 라디안. 작업 범위로 잘림
        # 넘어짐은 매 주기(감지 → PWM 낮추기 60 ms 안), 전압 · 온도는 20 주기마다 읽음
        robot.safety_step(tilt_deg=tilt_from(obs["imu"]), read_health=(step % 20 == 0))
```

- **⚠ 정정 (kitoru-rl 12-01 6130028): 끝까지 예행 도구에서 서보 힘 약화가 걸리지 않았습니다**(정지토크 기준값을 reset 앞에서 잡아 걸음마다 정격으로 덮어씀, 고침). 아래에서 **무효:** 서보 허용 폭 「0.5배」, 「거친 조건(서보 0.8 · 마찰 0.4 · 지연 30)」 수치 전부, 한계 지도의 서보 단계, 패드 + 겹침, 시험 95 시드 비교의 거친 조건 · 한계 확장, 센서 지연 30 · 40 ms 거친 조건. 실제 힘 약화는 더 가혹해 서보 허용 폭은 0.5배보다 좁을 수 있습니다(재측정 중). **그대로 유효:** 합친 조건 A, 마찰 · 패드(필요 0.35 / 여유 0.4), 명령 지연 · 센서 지연 단독, 시간 한도, IMU 치우침, 열 예행, 시험 95 가 미끄러운 바닥에서 시험 44 보다 +50 %p.
- **최종 실물 제어기 규칙 묶음 (kitoru-rl ffdb2a4 `docs/branches/fullseq.md` 「최종 규칙 예행」, 시드 3 × 768 세계 통과)** — 아래 낱 항목보다 이것이 앞섭니다:
  1. 정책 전환: 일어나기(· 누워 이동)로 들어갈 때만 0.25초 목표 선형 보간. 걷기로 들어갈 때는 보간 없음.
  2. 일어나기 시간 한도 20초(`duty: getup_timeout_s`).
  3. 넘어짐 감지: 25° 를 2주기(40 ms) 연속 넘으면 감지하고 Goal PWM 0.3배(`safety: fall_confirm_cycles: 2`, 코드에 들어감).
  4. 관측 지연 보정 가정 10 ms(일어나기 · 누워 이동). 걷기는 실물 `obs_age` 실측 전에는 끔.
  5. 서서 방향만 바꿀 때 앞 0.02 m/s 를 같이 줌.
  6. 머리 카메라 yaw 갱신 2초 권장, 10초까지 허용.
  7. 걷기 열 규칙(25 °C): 0.3 m/s 4초 걷고 26초 쉬기, 0.1 m/s 9.6 / 20.4초, 옆걸음 5.4 / 24.6초(`duty:`). 더운 날은 실측 뒤. 서보 70 °C 넘으면 쉬기가 먼저.
  - 끝까지 성공(누워 이동 → 일어나기 → 걷기 20초 → 돌기 → 서기 → 밀기 · 감지 → 일어나기 → 걷기, 누움 / 엎드림) [시뮬]: 합친 실물 차이 A 에서 카메라 2초 98.3 / 98.4 %, 10초 97.4 / 98.0, 없음 95.7 / 95.8 %. 거친 조건(+ 서보 0.8배 · 마찰 0.4 · 명령 지연 30 ms)에서 94.3 / 95.1, 91.7 / 93.1, 89.8 / 89.6 %. 넘어짐 감지는 밀려 넘어지는 세계에서 100 % 먼저 걸림. **[거친 조건 수치 무효 — 6130028]**
- **일어나기 배포본 = 시험 44 시드 1 그대로(`deploy/getup_t44_s1/`). 시험 95 는 쓰지 않습니다**(kitoru-rl 12-01 정정 2, 02deaf5 — 교체 추천 철회).
  - 서보 약화를 바로잡은 재측정, 끝까지 성공 %(누움 / 엎드림, 512 세계, 시험 44 s1 · 시험 95 s0 · 시험 95 s1 · 시험 97 s0) [시뮬]: 거친(서보 0.8 · 마찰 0.4 · 명령 지연 30 ms) 89 / 69 · 83 / 62 · 58 / 49 · 82 / 63, 서보 0.7배 단독 34 / 29 · 33 / 30 · 21 / 17 · 35 / 28, 거친 + 센서 지연 20 ms 79 / 49 · 63 / 38 · 41 / 24.
  - 시험 95 의 이득은 패드 없는 미끄러운 바닥뿐입니다. 패드(마찰 0.4 이상)를 붙이면 시험 44 도 바닥 0.2 까지 97–99 % 라 이득이 사라집니다 → **패드를 붙이는 전제로 시험 44 유지.**
  - **서보 허용 폭 = 정격 정지토크(시뮬 XL430 1.4 N·m)의 0.8배 이상**(kitoru-rl 12-01 43aeab6, 앞의 「0.5배」 대체). 끝까지 성공 %(누움 / 엎드림, 합친 A 에서 서보 배수만, 시험 44 s1) [시뮬]: 0.9배 95 / 98, 0.8배 87 / 87, **0.7배 29 / 30**, 0.6배 0 / 0. 0.8 → 0.7 사이가 낭떠러지이고 걷기가 먼저 무너집니다(서보 전류 제한 · 제동 쪽 토크 제한이 걷기 학습에 없었음, 다시 학습 시험 중).
  - **전압 하한 계산 [추정, e-manual 정지토크 9 V 1.0 · 11.1 V 1.4 · 12 V 1.5 N·m 직선 사이]:** 0.8배 = 1.12 N·m ≈ 서보 입력 9.6 V. 지금 저전압 정지 10.8 V(`safety: low_voltage_stop_v`)에서는 약 0.96배라 전압만으로는 여유가 있습니다. 다만 뜨거운 서보 · 개체 차이 · 걷는 중 순간 처짐은 이 계산에 없으므로 **실물에서 배터리 전압별 정지토크(또는 같은 자세의 최대 전류)를 재 kitoru-rl 에 넘기면 하한 전압으로 바꿔 줍니다.** `duty: getup_min_v` 11.1 V 도 그 값으로 다시 정합니다.
  - **뜨거운 서보가 더 큰 위험 [추정, kitoru-rl 12-01 첫 어림]:** 구리 권선 저항 +0.39 %/°C, 자석 약 −0.1 %/°C 로 치면 80 °C 에서 정지토크 약 0.78–0.8배(낭떠러지 바로 앞), 지금 쉬기 기준 70 °C 에서도 약 0.8배입니다. 30분 운용 예행 온도 궤적에 이 감소를 걸어 열 규칙(걷기 · 쉬기 비율, 온도 상한)을 다시 받을 예정입니다 — 그 전까지 `duty: rest_temp_c` 70 은 낮추면 낮췄지 올리지 않습니다.
  - **열 예행 결과 (kitoru-rl 12-01 52857c5, 30분 운용 128 세계, 열 계수 [추정]):** 지금 열 규칙(0.3 m/s 4초 걷고 26초 쉬기)을 지켜도 관절 중앙 57–60 °C(가장 뜨거운 곳 발목 피치 · 고관절 피치) → 정지토크 0.85배, 하위 1 % 0.78–0.80배. 넘어짐 없이 이어감 93 → 44.5 %(배터리 끝 0.85배 가정), 주위 40 °C 에서 20 %. **0.8배를 지키는 온도 상한: 열만 73 °C, 저전압 정지 배터리 0.96배를 곱하면 64 °C.** 서 있기만 해도 약 56 °C 라 걷기 비율만으로는 여유가 작고, 약 6 % 까지 줄여야 0.8배 선입니다 [어림]. 배터리 0.96 가정 · 새 걷기로 다시 잰 판(13:00) 뒤에 `duty: rest_temp_c`(지금 70)를 정합니다. 다음 후보: 쉬는 동안 서보 토크 끄기.
  - **걷기 정책 교체 — 서보 이어 학습 걷기 시드 0 (`deploy/walk_servo_s0`, 메인 판단으로 채택, 아래 「걷기 기본 정책」):** 서보 0.7배에서 걷기 단계 67 → 88–92 %, 처음부터 끝까지 31 → 42–45 %, 보통 · 거친 조건은 차이 1.4 %p 안. 대가: 보통 걷기 속도 0.250 → 0.236 m/s(−6 %, 시드 1 은 −13 % 로 기준 못 채움). 뜨거운 서보가 0.8배 근처까지 가므로 서보 약화에 강한 쪽을 고릅니다.
  - 엎드린 자세의 누워 이동(`crawl_t38_s0`)은 서보 0.8배에서 약 27 % 실패합니다(누워 이동 정책 약점).
- **요인별 한계 확정 (kitoru-rl fullseq, 끝까지 ≥ 80 % 기준):** 서보 힘 0.5배까지(0.4배 59–61 %), 명령 지연 50 ms 까지 89 %(**70 ms 16–17 %, 100 ms 0 % — 50 ms 넘는 주기는 절대 없어야 함**), 마찰 0.35 까지 94–96 %(0.3 경계 80–83 %), 센서 지연 20 ms 까지(**단, 다른 차이가 작을 때만 — 아래 12-01 정정**). 겹치면 하나씩 손실 합(약 6 %p)보다 크게(13 %p) 떨어집니다. **그래서 서보가 답을 놓칠 때의 SDK 기다림을 34 ms → 약 10 ms + 선 위 시간으로 줄였습니다**(`buses.opencr.latency_timer_ms: 4`, OpenCR 은 USB CDC 라 FTDI 지연 타이머가 없음 [확인 필요: 실물에서 정상 주기에 시간 초과가 안 나는지, 나면 6–8]). **[서보 부분 무효 — 12-01 정정 6130028 참고]**
- **실물 차이 허용 폭 (kitoru-rl `docs/branches/fullseq.md` 「한계 지도」, 카메라 2초, 시드 2):** 서보 힘 0.8배 · 발 마찰 0.4 · 명령 지연 30 ms · 센서 지연 20 ms 까지는 끝까지 85–86 %. 한 칸씩 넘으면 마찰 0.3 54–58 %(일어나기가 무너짐), 명령 지연 40 ms 55–56 %, 서보 0.7배 67–69 %, 셋을 같이 넘기면 13–15 % [시뮬]. **가장 민감한 것은 바닥 마찰(0.4 이상: 발 고무 패드 5개, 팔뚝 · 몸통 EVA 폼)과 명령 지연(30 ms 이하)** 입니다. 시험 바닥은 미끄럽지 않은 곳(매트 · 카펫)에서 합니다. 요인 하나씩만 거칠게 하면(센서 지연 10 ms, 기준 98 %): 서보 힘 0.6배까지 96 % 이상, 명령 지연 50 ms 까지 89 %, 마찰 0.4 까지 96 % · 0.3 은 80–83 %(일어나기 90 %) · 0.25 는 44 %(일어나기만 무너지고 걷기 · 돌기는 98 % 그대로). 겹침을 키우는 큰 몫은 센서 지연 20 ms 로 봅니다 [가설]. 제어기 설정(지연 보정 · 걷기 속도)으로는 못 메워 학습 몫입니다. **[서보 부분 무효 — 12-01 정정 6130028 참고]**
- **정책을 돌릴 때는 `profile_acceleration=0`(가속 제한 없음)으로 켭니다.** `arm()` 기본값 5 는 약 1.9 rad/s² 라 0.3° 움직이는 데만 약 75 ms 가 걸립니다 [추정, e-manual 단위 214.577 rev/min²]. 시뮬 서보 모델(kitoru-rl `envs/kitoru_walk/scene.py`)에는 가속 제한이 없고, 일어나기는 명령 지연 50 ms 에서 58–61 % 로 떨어집니다(30 ms 면 94–95 %, kitoru-rl 7a49b15). 손으로 움직이는 도구(`range_check.py`)는 기본값 그대로 둡니다.
- **시뮬과 같게 맞출 것 (kitoru-rl 확인 11-30):** 학습의 명령 지연은 순수 무반응 시간입니다. 걷기는 10–30 ms, 일어나기는 10–40 ms 를 2 ms 단위로 미뤄 그대로 내보내고, 그 뒤로는 kp · 정지토크 · 역기전력 속도 한계로만 움직입니다. 시뮬에는 가속 제한과 속도 프로파일이 둘 다 없습니다.
  - 그래서 받쳐 든 첫 시험이 끝나면 Profile Velocity 를 230(5.5 rad/s, XL430 무부하 약 6 rad/s 에 가까움) 또는 0 으로 둡니다.
  - 걷기의 목표 저역 거르기(α 0.5)는 정책이 이미 아는 몫입니다. `cmd_latency.py` 로 잰 순수 지연에 더하지 않습니다. 일어나기에는 거르기가 없습니다.
  - 7° 걸음 자르기는 실물에만 있습니다(시뮬에 없음). 지연과 따로 봅니다.
- **`profile_velocity=0`(속도 제한 없음)으로 시작하지 마세요.**
  - 정책이 튀는 목표를 내면 서보가 최고 속도로 갑니다.
  - 처음에는 위처럼 상한을 두고(2.4 rad/s 면 걷기가 제대로 안 됩니다), 받쳐 든 시험이 끝나면 **230(5.5 rad/s)** 으로 올립니다. 걷기 정책(0.3 m/s)은 관절 속도 상위 1 % 3.3, 최대 4.94 rad/s, 가장 빠른 고관절 피치 최대 4.5 rad/s 를 씁니다 [시뮬 실측, kitoru-rl `docs/branches/robust.md` 2026-11-29]. 실물 무부하 속도가 이보다 낮으면 고관절 피치가 먼저 한계에 닿으니 조립 뒤 잽니다.
  - 명령마다 7° 상한(7절)은 그 밖의 두 번째 울타리입니다. 걷기에서 7° 를 넘는 명령은 0.11 % 이하이고 넣어도 결과가 같습니다 [시뮬 실측].
  - **일어나기 정책은 7° 상한을 끕니다: `PolicyIO(robot, imu=imu, max_step_rad=math.inf)`.** 일어나기는 목표를 범위 끝에서 끝으로 일부러 뜁니다(일어나는 동안 7° 넘는 명령 28–30 %). 상한을 걸면 일어난 비율이 10° 91–93 %, 7° 77–78 %, 5° 71–75 % 로 떨어집니다(상한 없음 99.8–100 %) [시뮬 실측, kitoru-rl `docs/branches/getup.md` 796dcb5]. 시뮬은 서보 속도 · 토크 한계만으로 점프를 흡수했습니다.
  - **정책 입력의 「직전 행동」 칸에는 정책이 낸 원래 행동을 넣습니다** — 자른 목표를 넣으면 일어나기가 31–34 %(끝까지 서 있기 1–2 %)로 무너집니다 [시뮬 실측]. 걷기도 같습니다.
  - **관측 지연 예산 20 ms(센서 읽기 시작 → 목표 쓰기)** (kitoru-rl 98fbe2c `docs/branches/getup.md`): 일어나기 정책은 관측이 20 ms 늦으면 99.6 %, 40 ms 면 83 %(끝까지 서 있기 76–77 %), 60 ms 면 36–37 % 입니다 [시뮬 실측]. 서보 명령 지연은 학습에 있었지만 관측 지연은 없었습니다(0–40 ms 를 넣은 이어 학습 시험 중).
    - 가끔 튀는 지연은 괜찮습니다: 걸음의 10 % 까지 20–40 ms 묵은 관측이 끼어도 99.2–100 % 입니다. 위험한 것은 계속 늦는 경우입니다(고정 40 ms 80–85 %) [시뮬 실측, kitoru-rl 7467620].
    - 어림 [추정]: 서보 17개 Sync Read 1 Mbps · Return Delay 0 은 선 위 4.9 ms + USB 왕복 1–2 ms, IMU 읽기(가상 ID) 1–2 ms, Jetson 정책 계산 약 1 ms(걷기 거울 평균은 두 번) → **합 약 8–11 ms 로 20 ms 안**입니다. 실측이 필요합니다.
    - 위 고리 순서(읽기 → 정책 → 쓰기, 전압 · 온도 읽기는 쓴 뒤)를 지킵니다. 읽기와 쓰기 사이에 다른 일을 넣지 않습니다.
    - `PolicyIO` 가 매 주기 지연을 잽니다: `io.timing.summary()["obs_age"]`(평균 · 최대 ms), 예산을 넘은 주기 수 `io.late_cycles`. 받쳐 든 시험에서 최대가 20 ms 를 넘으면, 먼저 서보 하나가 답을 놓쳐 SDK 가 약 34 ms 기다린 주기인지 보고(5절), 그다음 2 Mbps 로 올립니다(선 위 2.4 ms).
    - **명령 지연 재기** = `python tools/cmd_latency.py --port /dev/kitoru_opencr --joint <관절> --profile-acceleration 0`(기본 관절 `R_elbow`). 다리 관절은 들어 올려서 잽니다. 목표 쓰기 직전부터 Present Position 이 0.3° 넘게 바뀐 첫 읽기까지이고, 읽기 한 주기만큼의 반올림 · 서보가 실제로 움직이기 시작하는 시간 · 프로파일 가속 시간이 들어간 위쪽 값입니다.
      - **정정(kitoru-rl 12-01 554887c, 일어나기 시험 95 s1 · 보정 10 ms 켬, 끝까지 % 누움 / 엎드림) [시뮬]: 서보 0.8배 · 마찰 0.4 · 명령 지연 30 ms 가 겹친 거친 조건에서는 센서 지연 20 ms 가 한계입니다** — 10 ms 97.9 / 95.9, 20 ms 90.8 / 88.3, 30 ms 71.5 / 67.0, 40 ms 40.4 / 32.2(합친 조건 A 만이면 30 ms 93.6 / 93.8, 40 ms 83.2 / 84.0). 20 ms 에서 보정을 끄면 2–9 %p 더 내려갑니다. 무너지는 단계는 늘 일어나기. **[거친 조건 수치 무효 — 6130028, 센서 지연 단독은 유효]**
      - **순서: 실물 `obs_age` 재기 → 20 ms 이하면 지금 규칙 그대로, 20 ms 넘으면 지연 보정을 잰 값으로 켜고 서보 · 마찰 여유(패드 0.4 이상, 서보 온도 낮게)를 더 확보합니다.** `PolicyIO.OBS_AGE_BUDGET_S = 0.020` 이 이 한계와 같습니다.
      - 두 값(`obs_age` + 명령 지연)을 합쳐 kitoru-rl 에 넘깁니다. 하나씩은 괜찮아도 겹치면 무너집니다: 서보 0.8배 + 마찰 0.4 + 명령 지연 50 ms + 관측 지연 20 ms 가 겹치면 일어나기 55–61 %, 하나씩은 99 % 안팎 [시뮬 실측, kitoru-rl de92b84 `deploy/getup_t44_s1/DEPLOY.md` 9-3절].
      - **프로파일 가속이 지연의 대부분일 수 있습니다.** `arm()` 기본 Profile Acceleration 5(× 214.577 rev/min² ≈ 1.9 rad/s²)이면 0.3° 를 지나는 데만 이상적으로 약 75 ms 입니다 [추정: e-manual 단위로 계산, 도구가 출력]. 위 예시 `arm()` 도 이 기본값을 씁니다. 그래서 두 번 잽니다: 먼저 `--profile-acceleration 0`(가속 제한 없음) — **이 값을 명령 지연으로 kitoru-rl 에 넘깁니다**. 그다음 정책 `arm()` 과 같은 `--profile-velocity` · `--profile-acceleration` 으로 — 가속 시간이 얼마나 더해지는지 봅니다.
      - Return Delay Time 0 을 확인합니다(공장값 250 = 500 µs). 이 값은 읽기 답만 늦추고, 목표 쓰기에는 상관없습니다.
      - Status Return Level 은 **2 그대로** 둡니다. 지금 코드에서 목표 각 쓰기(`command_positions` → `DxlBus.sync_write`)는 Sync Write 라 답이 없고 기다리지 않습니다(Status Return Level 과 상관없음). 반면 레지스터 하나 쓰기(`DxlBus.write`, `write*TxRx`)는 답을 기다리고, `arm()` 은 Status Return Level 2 가 아니면 토크를 켜지 않습니다. 1 로 바꾸면 `arm()` 이 거부하고, 고쳐도 하나 쓰기마다 답을 기다리다 시간 초과가 납니다.
  - **걷기 기본 정책 = `deploy/walk_servo_s0/policy_sym.onnx` (kitoru-rl 12-01 be347f8, 서보 약화 · 전류 제한 이어 학습).** 입출력 · 파일 구성이 walk_symact_s0 와 같아(관측 62 열 순서, 행동 17, 배율 0.2, 거르기 0.5, 0.02 s, 거울 짝 표, DEPLOY.md 2절) 코드는 그대로 두고 ONNX 만 바꿉니다. 서보 0.7배 + 전류 제한에서 넘어짐(센서 지연 20 · 30 · 40 ms): servo_s0 0.3 · 1.7 · 5.2 %, symactod 18–27 %, symact 7.7–14.6 % [시뮬]. 대가: 서보 정상일 때 앞 속도가 symactod 의 71–79 %(0.21 · 0.19 · 0.17 대 0.26 · 0.26 · 0.24 m/s), 40 ms 넘어짐 2.1 %. **관측 지연 판(`walk_symactod_s0`)은 실물 `obs_age` 가 30 ms 이상이고 서보가 정상일 때만 함께 둡니다**(아래 symact 의 12 ms 규칙을 대신함). 아래 symact 기록은 되돌림용입니다.
  - (되돌림용 symact) **`deploy/walk_symact_s0/policy_sym.onnx` (kitoru-rl e55c032, DEPLOY.md 6-5절).** 지금 배포본보다 0.3 m/s 속도 오차 ×0.885, 0.1 m/s ×0.82, 배터리 ×0.98, 돌기 0 흐름 0.35 → 0.13 °/s [시뮬 실측, 두 시드]. **반드시 `policy_sym.onnx` 로 돌립니다**(같은 가중치를 그냥 돌리면 대칭이 아님).
    - 걷기의 관측 지연 기준은 **정상 주기 10 ms 안**입니다. 한 걸음보다 짧은 지연에서 앞 0.3 m/s 오차는 0 ms 0.042–0.045, 10 ms 0.050–0.053, 15 ms 0.058–0.060 m/s 로 1 ms 마다 2–3 % 씩 완만히 늡니다(무너지지 않음).
    - (symact 를 쓸 때만) 실물 `obs_age` 평균이 12 ms 를 넘으면 `deploy/walk_symactod_s0/policy_sym.onnx` 로 바꿉니다. 12 ms 아래에서는 symact 가 낫습니다.
    - 조립 뒤 잴 것 두 가지: ① `io.timing.summary()["obs_age"]` 평균 · 최대 ② 명령 지연(목표 쓰기 → 서보가 움직이기 시작, 학습은 10–30 ms 를 흔듦, `tools/cmd_latency.py`). 둘 다 kitoru-rl 에 넘겨 두 지연을 합친 값으로 다시 판단합니다.
  - (옛 배포본 res_sl2_hh 기록) **거울 평균 `policy_sym.onnx`** (kitoru-rl 06ec3fd, `deploy/walk_res_sl2_hh_s0/DEPLOY.md` 6-3절). 정책을 그대로 한 번, 좌우 뒤집어 한 번 계산해 평균 낸 것이고, 두 계산이 ONNX 안에 들어 있어 입력(관측 62) · 출력(행동 17)은 `policy.onnx` 와 같습니다. 바꿔 끼우기만 하면 됩니다. 돌기 명령 0 에서 정책이 혼자 도는 흐름이 1초에 0.3–0.4° → 0.06–0.08° 로 줄고, 속도 오차 · 배터리 · 관절 RMS · 넘어짐은 거의 같습니다 [시뮬 실측, 시드 0 · 1]. 「직전 행동」 칸에는 **평균 낸 뒤의 원래 출력**(×0.2 · 저역 거르기 · 7° 자르기 전)을 넣습니다. 서보 관성 좌우 차(로봇마다 ±2 °/s)와 자이로 치우침은 그대로라 yaw 바깥 고리와 카메라 방향 기준은 계속 씁니다.
  - **일어나기 · 누워 이동으로 들어갈 때만 서보 목표를 0.25초 동안 선형 보간합니다. 걷기로 들어갈 때는 보간하지 않습니다** (kitoru-rl 정정 11-30, 걷기 DEPLOY 6-10 · 8절). 보간하면 목표 튐이 116–169° 에서 최대 21° 로 줍니다. 보간하는 0.25초 동안은 7° 걸음 자르기를 겹치지 않습니다(`max_step_rad=math.inf`).
    - 걷기로 들어갈 때 보간하면, 서 있을 때 떨림이 큰 일어나기 정책 뒤에서 걷기 넘어짐이 38–42 % 가 됩니다(보간 없으면 4–9 %, 지금 배포본 시험 44 는 어느 쪽이든 0–4 %). 걷기 정책이 첫 걸음부터 바로 자세를 고치게 둡니다. 이때 목표 튐(최대 약 150°)은 걷기의 7° 자르기가 맡고, Profile Velocity 제한은 두지 않습니다 [추정, 실물 확인 필요].
    - 본보기 제어기는 kitoru-rl `scripts/full_sequence_rehearsal.py` 위쪽 「제어기」 구역(numpy + onnxruntime, 처리 순서 ①–⑩)입니다.
  - **머리 카메라 방향 갱신 주기:** 걷기 20초 방향 오차 p90 이 2초마다 6.8°, 5초 10.1°, 10초 16.2°, 카메라 없음 32.8° 입니다. 방향 7° 안은 2초 이하, 끝까지 넘어지지 않고 가는 데는 10초 이하 [시뮬, 시드 하나].
  - **서서 방향만 바꿀 때 앞 명령을 0 으로 주지 않습니다.** 걷기 정책은 앞 0 에서는 돌지 않으므로 앞 0.02 m/s 를 같이 줍니다. 대신 90° 돌 때 0.3–0.45 m 앞으로 나갑니다(kitoru-rl DEPLOY 6-9절).
  - 전체 예행(누워 이동 → 일어나기 → 걷기 → 돌기 → 서기 → 밀림 · 감지 → 일어나기 → 걷기): 3차(시드 3)에서 끝까지 카메라 없음 94–96 %, 카메라 2초 96–98 %, 10초 96–99 %(누움 · 엎드림 시작, 흩어짐 ±2 %p) [시뮬, 1차 63–66 % 는 방향 한계를 잡음 몫 없이 잰 값].
  - **누워 이동 정책 `deploy/crawl_t38_s0/crawl_policy.onnx`** (kitoru-rl 0ecc3ae): 관측 60 → 행동 17(정규화 포함), 목표 = 기본 자세 + 0.6 × 행동, 저역 거르기 없음(일어나기와 같은 꼴). 7° 상한을 견딥니다.
    - **정책을 바꿀 때 명령 칸 57–59 를 다시 채웁니다.** 누워 이동은 (앞 × 10, 옆 × 10, 0), 일어나기는 모두 0 입니다. 0 이어야 할 칸에 값이 남으면 정규화 때문에 100배로 들어가 망가집니다.
    - **연속으로 쓰지 않습니다.** 17관절 중 33–41 % 가 연속 한계 RMS 0.47 N·m 를 넘습니다(열 벌점 학습으로도 안 줄었음). 짧게 쓰고 쉽니다.
    - 관측 지연 보정은 누워 이동에서 켜 둡니다(지연 40 ms 에서 거리 ×0.8 → ×1.0, 지연 0 에서도 손해 없음). 약한 것: 관측 잡음 4배, 데드밴드 4°, 관측 지연 40 ms 이상 [시뮬 실측].
  - **일어나기 시간 한도는 20초입니다**(`duty: getup_timeout_s`). 배터리가 낮거나 지연이 크면 일어나는 데 3–5초, 꼬리는 10초를 넘습니다. 10초로 자르면 거친 조건 전체 예행이 76–80 %, 20초면 93–95 % 입니다 [시뮬, kitoru-rl DEPLOY.md 9-5절].
  - **일어난 뒤에는 곧바로 걷기 정책으로 넘깁니다(또는 쉬는 자세).** 일어나기 정책으로 계속 서 있으면 열 부담이 큽니다. 20초 서 있기에서 RMS 0.47 N·m 넘는 관절이 보통 조건 4개(2초 창 초과 14 %), 관측 지연 20 ms 6개(36 %), 합친 실물 차이 10개(37 %)입니다. 걷기 정책의 서 있기는 약 3 W 입니다 [시뮬 실측, kitoru-rl DEPLOY.md 9-4절].
  - **관측 지연 보정(학습 없음, kitoru-rl DEPLOY.md 9-5 · 6-8절):** 늦은 센서 값을 관절 속도 · 각속도로 앞으로 예측해 정책에 넣습니다.
    - 일어나기: 잰 `obs_age` 만큼 켜고, 모르면 0.5 걸음(10 ms)으로 켭니다. 지연 40 ms 에서 83 → 89–90 %, 지연 0 에서 손해 2 %p 이내입니다. 미끄러운 바닥(마찰 0.3)에서는 −5–10 %p 라서 끕니다.
    - 걷기: `obs_age` 평균이 8 ms 이상일 때만 그 값으로 켭니다. 실측 전에는 끕니다.
    - 둘 다 실물 `obs_age` 실측을 kitoru-rl 에 넘긴 뒤 최종으로 정합니다.
  - **실물 시험 바닥에는 5 mm 넘는 문턱을 두지 않습니다.** 걷기 기본 정책은 5 mm 문턱은 거의 넘지만(넘어짐 2–3 %), 10 mm 면 76–78 %, 15 mm 면 98–99 % 넘어집니다 [시뮬 실측, c431abb]. 정책이 바닥을 못 보기 때문이고, 문턱을 섞어 학습하면 평지 배터리가 +22–29 % 늘어 접었습니다. 문턱을 카메라로 보고 멈추거나 피하는 것은 실물 코드 몫입니다.
  - 제자리 돌기는 관절 헐거움(백래시 · 데드밴드)에 약합니다: 0.25° 면 그대로, 0.5° 면 돌기 85 %, 1.0° 면 66 % [시뮬 실측]. 조립 뒤 고관절 요 · 롤 헐거움을 잽니다.
- **관절 순서는 YAML `joints:` 순서입니다.** 시뮬도 같은 순서로 맞추면 됩니다.
- **각도는 로봇 기준 라디안입니다(방향 · 영점 적용 뒤).** MuJoCo 관절 각과 같은 뜻이 되게 방향 · 영점을 맞춥니다.
- **IMU 는 `OpenCRImu`(3.1절)를 넘깁니다.** 넘기지 않으면 `NullImu` 라 `obs["imu"]` 가 None 입니다. 넘어짐 감시에는 `tilt_deg(*obs["imu"]["roll_pitch"])` 를 씁니다.
- `obs["timing"]` 에 그 주기의 서보 읽기 · IMU 읽기 초가, `io.timing.summary()` 에 평균 · 최대가 남습니다.

## 9. 원본(`legacy/XL430_robot_base.py`)과 비교

| 항목 | 원본 | 새 코드 | 같은가 |
| --- | --- | --- | --- |
| 읽기만 | `python XL430_robot_base.py` | `python tools/read_demo.py` | 같음. 출력 글자까지 같음(시험 `test_read_only_prints_the_same`) |
| `--demo` | 약 5° → 원래 자리, 0.05 초마다 도착 확인 | `python tools/read_demo.py --demo` | 같음. 보내는 목표 패킷이 바이트까지 같음(`test_demo_sends_identical_goal_packets_and_restores`) |
| 기본 포트 | `COM3` | `bench_legacy.yaml` 의 `COM3`(v20 YAML 은 `/dev/ttyACM0`) | 같음 |
| 관절 설정 | 코드 안 `JOINTS`(ID 6 · 7 · 12) | `config/bench_legacy.yaml` | 같은 값 |
| 모델 확인 | ping 해서 1060(XL430)만 허용 | 관절마다 YAML 모델 번호와 대조 | 넓힘 |
| 토크 켜기 전 점검 | 위치 모드 · 토크 꺼짐 · Status Return Level 2 · 워치독 0 · 오류 0 · 지금 위치가 한계 안 | 같음 | 같음 |
| 토크 켤 때 | 가속 5 · 속도 15 → 지금 위치를 목표로 → 토크 켜기 → 3 tick 넘게 밀리면 취소 | 같음(가속 · 속도 · Goal PWM 을 인자로 바꿀 수 있음) | 같음(기본값) |
| 끌 때 되돌리는 값 | 가속 · 속도 · 목표 위치 | 같은 셋 + Goal PWM | 하나 더 |
| 범위 밖 명령 | 거부(`ValueError`) | 먼저 소프트웨어 한계로 **자르고**, 그 tick 이 서보 위치 한계 밖이면 거부 | 다름(스펙: 자르기). 데모의 「5° 갈 자리가 있나」 검사는 원본처럼 거부 방식(`target_tick`) |
| 한계 없는 관절 | 서보 위치 한계만 검사 | `require_soft_limits: false`(시험대)면 원본과 같음. v20 은 거부 | 시험대는 같음 |
| 읽는 값 | 속도 · 위치(128 번지 8 바이트) | 부하 · 전류 + 속도 · 위치(126 번지 10 바이트) | 넓힘 |
| 여러 관절 쓰기 | Sync Write 한 패킷 | 같음(버스마다 한 패킷) | 같음 |
| 통신 오류 | `RuntimeError` | `DxlCommError` · `DxlDisconnected`(둘 다 `RuntimeError`), 끊긴 서보 이름 표시 | 넓힘 |

## 10. 하드웨어 없이 시험

```bash
cd robot
mkdir -p tmp/pytest
uv run --no-project --python 3.12 --with pytest --with pyyaml --with dynamixel-sdk python -m pytest -q -p no:cacheprovider --basetemp=tmp/pytest
rm -rf tmp && find . -name __pycache__ -prune -exec rm -rf {} +
```

- `--basetemp` 를 주지 않으면 pytest 가 `/tmp` 에 씁니다.
- `tests/test_regressions.py` 는 2026-11-26 검토에서 나온 결함 10개(Ctrl-C 뒤 포트 잠금, 넘어짐 PWM 재시도, 교정 안 된 관절 거부, Watchdog, 비상정지 재시도, 한 번 움직이는 양, PWM 되돌리기, 범위 확인 인자, 설정 덮어쓰기, 영점 저장)를 다시 막는 시험입니다.

- `tests/fake_dxl.py` 는 SDK 의 `PortHandler` 를 바꿔 끼운 가짜 직렬 포트입니다.
  - 그 뒤에 가상 X430 서보가 있어서, 진짜 dynamixel-sdk 가 만든 패킷 바이트를 받아 답합니다.
  - 답하는 명령: PING, READ, WRITE, SYNC READ, SYNC WRITE, 브로드캐스트.
  - 토크가 켜져 있으면 EEPROM 쓰기를 거부합니다.
- 원본 스크립트도 같은 가짜 서보에 붙여서 새 도구와 출력 · 패킷을 비교합니다.
- `tests/test_opencr_imu.py` 는 펌웨어의 보드와 무관한 부분(`bridge_core.cpp`)을 PC 의 g++ 로 공유 라이브러리로 빌드해(`--basetemp` 안), 진짜 dynamixel-sdk → 펌웨어 코어 → 가짜 서보로 패킷을 왕복시킵니다(`tests/fake_opencr.py`). g++ 가 없으면 그 시험은 건너뜁니다.
  - 확인하는 것: CRC · 스터핑이 SDK 와 같음, PING · READ 200 이 버스에 안 나감, 스터핑된 답, 오류 답, 서보 패킷이 바이트 하나 안 바뀌고 넘어감, 브로드캐스트가 바로 넘어감, 멈춘 앞머리를 시간 초과로 넘김, 필터 시작 자세가 가속도와 같음, 준비 안 된 IMU 거부, 회전행렬 부호, `PolicyIO` 시간 기록, 수평 영점 보정(`r_level` 적용 · 저장 · 다시 돌려도 같음 · 15° 초과와 움직임 거부).
- 펌웨어 전체(`.ino`)는 `arduino-cli compile --fqbn OpenCR:OpenCR:OpenCR` 로 컴파일만 확인했습니다(2026-11-28, 보드 패키지 1.5.3, 129,640 바이트). 실물 보드에서는 안 돌렸습니다.

## 11. [확인 필요] 모음

- OpenCR 에 올라간 펌웨어가 `usb_to_dxl` 다리인지, 2 · 4 Mbps 를 넘기는지, TTL 셋이 한 버스인지, 서보 전원 경로 · 10 A 퓨즈와 넘어질 때 순간 전류.
- OpenCR USB VID:PID(`0483:5740` 로 가정).
- Jetson 에서 uv Python 3.12 가 도는지.
- Fast Sync Read 지원 펌웨어 버전.
- `joints_v20.yaml`:
  - ID · 방향 · 영점은 모두 자리표시입니다(조립 후 확정).
  - 고관절 롤 범위는 비어 있습니다(v20 범위 검사 후 채움).
  - 고관절 피치는 「v19 표 ∩ v20 설계 범위」라 v20 검사로 다시 봐야 합니다.
  - `nod_crank` 는 크랭크 각 범위(−70~40°)이고, 머리 각 한계(−20.8~28°)를 크랭크 각으로 바꾸지 않았습니다.
  - 짝 관절 제한은 자리만 있고 꺼져 있습니다.
  - 모든 관절이 `calibrated: false` 입니다.
- Bus Watchdog 이 발동할 때 토크가 켜진 채 붙잡는지(e-manual 에 없음), XL430 에서 Sync Write 가 시계를 되돌리는지.
- 저전압 경고 11.1 V, 온도 여유 10 · 3 °C 는 정한 값이 아니라 출발점입니다.
- 제어 주기 표의 USB 2 ms · 컴퓨터 0.1 ms/서보는 추정입니다. `read_demo.py --rate` 로 실측해야 합니다.
- IMU 펌웨어(3.1절): 칩 축 ↔ 보드 축(`r_board_chip`), 가속도 눈금 16384 LSB/g, 서보가 Sync Read 에서 앞 ID 답을 기다리는지, USB 포트를 열 때 OpenCR 이 다시 시작하는지, 업로드에 부트로더 모드 · udev 규칙이 필요한지, 실물 중계 지연(`loop_max_us`)과 IMU 읽기 시간, 몸통 축이 MuJoCo `torso` 축과 같은지, 보드에 ICM-20648 대신 MPU9250 이 달린 초기 판이면 칩 축 배치가 다를 수 있음(라이브러리는 찾은 칩을 쓰고, 눈금은 둘 다 ±2000 °/s · ±2 g 로 같음), 자이로가 늦는 정도.
