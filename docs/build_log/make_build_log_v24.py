"""v24 부품 · 나사 기록 장(docs/BUILD_LOG_v24.md)의 빈 표를 만든다 — 부품은 out24/PRINT_v4/parts.json, 걸음은 out24/order_v24.json.

python3 docs/build_log/make_build_log_v24.py          (레포 루트에서, 표준 라이브러리만)
이미 있는 BUILD_LOG_v24.md 는 덮지 않는다(적힌 기록을 지키려고). 다시 만들려면 --force — 그때는 기록이 지워진다.
"""
import collections
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/BUILD_LOG_v24.md"
NAME = {"leg_yaw": "고관절 요", "leg_roll": "고관절 롤", "leg_link": "허벅지 · 정강이(같은 부품)", "leg_ankle": "발목",
        "foot_R": "오른발", "foot_L": "왼발", "pelvis": "골반", "hatch": "배터리 문", "tray": "선반", "chest": "가슴",
        "back_panel": "등 문", "deck": "덱(윗판)", "head_shell": "머리 껍데기", "face": "얼굴(흰 판)",
        "face_back": "얼굴 뒤(남색 판)", "ear": "귀", "arm_upper": "위팔", "arm_fore": "아래팔 · 손",
        "bushing_6805": "요 베어링 대신 부시"}
ONE_LEG = {"leg_yaw": 1, "leg_roll": 1, "leg_link": 2, "leg_ankle": 1, "foot_R": 1}  # 한쪽 다리 6개(점검 문서 1번)

if OUT.exists() and "--force" not in sys.argv:
    sys.exit(f"{OUT} 가 이미 있습니다 — 기록을 지키려고 덮지 않습니다(--force 로 새로 만듦)")
parts = json.loads((ROOT / "out24/PRINT_v4/parts.json").read_text(encoding="utf-8"))
order = json.loads((ROOT / "out24/order_v24.json").read_text(encoding="utf-8"))
assert set(ONE_LEG) <= {p["part"] for p in parts}

lines = [
    "# 키로 v24 부품 · 나사 기록 (PRINT_v4)",
    "",
    "뽑은 부품과 조립하다 생긴 일을 한 곳에 적습니다. 다음 판에서 같은 자리를 또 고치지 않으려고 둡니다.",
    "",
    "**적는 법:** 소유자는 한 줄만 말씀하시면 됩니다 — 「오른다리 3 나사 막힘」 · 「leg_link 하나 뽑음」 · 「발목 포크 부러짐」. 세션이 아래 표의 그 칸에 날짜와 함께 적습니다.",
    "걸음 이름은 조립 순서(`out24/order_v24.json`)의 이름이고, 조립도(`out24/assembly_drawing/kiro_v24_assembly.pdf`)는 오른쪽만 그렸으니 왼쪽은 같은 번호입니다.",
    "",
    "## 1. 뽑은 부품",
    "",
    "한쪽 다리 6개를 먼저 뽑습니다(약 10.8시간, `docs/REVIEW_20261220.md` 1번). 표는 그 6개가 먼저입니다.",
    "",
    "| 파일 | 이름 | 필요 | 뽑음(날짜 · 개수) | 출력 문제(휨 · 떨어짐 · 실 끌림) |",
    "|---|---|---|---|---|",
]
for one_leg_first in (True, False):
    for p in parts:
        if (p["part"] in ONE_LEG) != one_leg_first:
            continue
        need = f"{p['count']}" + (f" (한쪽 다리 {ONE_LEG[p['part']]})" if one_leg_first else "")
        lines.append(f"| `{p['group']}/{p['part']}_x{p['count']}.stl` | {NAME.get(p['part'], p['part'])} | {need} |  |  |")
lines += [
    "",
    "## 2. 조립 걸음",
    "",
    "나사: M2.5 × 8 은 서보 · 판, M2 × 5 는 혼(`out24/PRINT_v4/README.md` 「나사 · 살 것」). 구멍이 막혔으면 드릴 지름도 적습니다(M2.5 관통 Ø3.2 · 태핑 밑구멍 Ø2.2, M2 관통 Ø2.4).",
    "",
    "| 걸음 | 나사 | 한 날 | 막힌 · 안 맞은 구멍 | 부러진 · 금 간 곳 | 나사 조일 때 벽이 휘나 | 메모 |",
    "|---|---|---|---|---|---|---|",
]
for step in order:
    count = collections.Counter(s[0] for s in step["screws"])
    screws = " · ".join(f"{k.replace('x', ' × ')} {v}" for k, v in sorted(count.items())) or "없음"
    lines.append(f"| {step['name']} | {screws} |  |  |  |  |  |")
lines += [
    "",
    "## 3. 그 밖에 생긴 일",
    "",
    "(날짜 · 무엇 · 어디 · 어떻게 풀었나)",
    "",
]
OUT.write_text("\n".join(lines), encoding="utf-8")
print(f"{OUT.relative_to(ROOT)}: 부품 {len(parts)}종 · 걸음 {len(order)}개")
