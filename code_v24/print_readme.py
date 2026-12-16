import json,sys,os; sys.path.insert(0,".")
import mass as W; print("장식", W.COSMETIC)
R=json.load(open("../out24/PRINT_v4/parts.json")); G={r["part"]:r for r in json.load(open("../out24/strength_time.json"))["v24"]}
KO=dict(leg_yaw="고관절 요",leg_roll="고관절 롤",leg_link="허벅지 · 정강이(같은 부품)",leg_ankle="발목",foot_R="오른발",foot_L="왼발",pelvis="골반",hatch="배터리 문",tray="선반",chest="가슴",back_panel="등 문",deck="덱(윗판)",head_shell="머리 껍데기",face="얼굴(흰 판)",face_back="얼굴 뒤(남색 판)",ear="귀",arm_upper="위팔",arm_fore="아래팔 · 손",bushing_6805="요 베어링 대신 부시")
BRIM={"leg_link","leg_yaw","leg_ankle","hatch"}
def how(n):
    if n.startswith("foot"): return "**속 100 %**"
    if n in W.COSMETIC: return "벽 2줄 · 속 10 %"
    return "벽 4줄 · 속 20 % 이상"
rows=[]
for r in R:
    n=r["part"]; g=G.get(n); rows.append(f"| `{r['group']}/{n}_x{r['count']}.stl` | {KO[n]} | {r['count']} | "+" × ".join(f"{v:.0f}" for v in r["size"])+f" | {how(n)} | {'브림 5 mm' if n in BRIM else '–'} | "+(f"{g['g_print']:.0f} g · {g['hours']:.1f} 시간" if g else "–")+" |")
steps=[s["name"] for s in json.load(open("/raid/kiro-ai/kiro_v24/steps/steps.json"))]
open("../out24/PRINT_v4/README.md","w").write(f"""# 키로 출력 묶음 v4 (설계 v24, 2026-12-16)

**출력 가능: 예.** 18종 27개, 모두 서포트 없이 뽑습니다. 파일은 놓을 방향 그대로이니 **돌리지 말고** 올립니다. 실물 출력 확인은 아직입니다.

1. 아래 표의 STL 을 개수만큼 뽑습니다(서포트 끔, 층 0.3 mm 이하, 판 220 × 220).
2. 조립은 `../assembly_drawing/kiro_v24_assembly.pdf`(일곱 쪽) 순서대로 합니다. 3D 는 `../kiro_v24_assembly.stp`.
3. v3 와 v4 부품은 **섞지 않습니다**(서보를 잡는 자리가 다릅니다). v3 를 마저 뽑아 쓰거나, v4 로 다시 뽑습니다.

## 뽑을 것

크기는 판 위 가로 × 세로 × 높이(mm). 무게와 시간은 한 개 값, 추정입니다(6 mm³/s + 층마다 6초).

| 파일 | 이름 | 개수 | 크기 | 벽 · 속 | 판 붙임 | 한 개 |
|---|---|---|---|---|---|---|
"""+"\n".join(rows)+f"""

- 부시는 6805 베어링이 없을 때만 뽑습니다.
- 머리 껍데기는 판을 거의 다 씁니다(208 × 208). 45° 돌려 놓은 그대로 올립니다.
- `leg_link` 는 높이 113 mm 인데 판 닿는 넓이가 279 mm² 입니다. 브림이 없으면 넘어질 수 있으니 꼭 켭니다.

## 나사 · 살 것

| 품목 | 수 | 쓰는 곳 |
|---|---|---|
| M2.5 × 8 태핑 나사 | 154 | 서보 몸, 부품끼리 |
| M2 × 5 냄비머리 나사 | 98 | 서보 혼 · 아이들러 94, 카메라 4 |
| 베어링 6805 (25 × 37 × 7) | 2 | 고관절 요 (없으면 부시) |
| 고무 패드 Ø12 × 6 | 10 | 발바닥 |
| 에폭시 | 조금 | 베어링, 요 허브, 얼굴 뒤 판 |
| 케이블 타이 2.5 mm | 20 | 선 정리, 강압기 |

v3 에서 쓰던 M2.5 × 10 · × 6, M2 × 6, 베어링 688 · 684, 강철 축 · 핀, 자석은 필요 없습니다.

## 구멍 (작게 나오면 드릴로 넓힘)

| 구멍 | 파일 지름 | 드릴 |
|---|---|---|
| M2.5 지나는 구멍 | 3.2 | 3.0 – 3.2 |
| M2.5 박히는 구멍 | 2.2 | 2.0 – 2.2 |
| M2 지나는 구멍 / 머리 자리 | 2.4 / 4.8 | 2.3 – 2.4 / 4.5 – 4.8 |
| M2 박히는 구멍(카메라) | 1.6 | 1.5 – 1.6 |

## 이미 뽑은 v3 에서 다시 쓰는 것
- 출력 부품: 요 부시 하나뿐입니다(`bushing_6805_hip_yaw`, 같은 자리 · 허브 틈 한쪽 0.3 mm 라 뻑뻑하면 안쪽을 사포로 넓힘). 나머지는 모양이 달라 못 씁니다.
- 사 둔 것: 서보 17개, M2.5 × 8 과 M2 × 5 나사, 6805 베어링, 고무 패드, 전자 부품 모두 그대로 씁니다.

## 조립 순서
그림은 27걸음(왼쪽 다리 · 팔은 같은 순서로 한 번 더, 모두 41걸음). 서보는 끼우기 전에 ID 와 0점을 맞춥니다.

"""+"\n".join(f"{i+1}. {s.replace('오른다리','다리').replace('오른팔','팔').replace('2R:','2:').replace('3R:','3:')}" for i,s in enumerate(steps))+"\n")
