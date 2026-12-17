#!/usr/bin/env python3
"""접근 지도 갈래 그림 셋 — 몸 모양 · 서보 · 출력.
실행: CLAUDE_CONFIG_DIR=/home/kiro-ai/NAJY/.claude-najy /home/kiro-ai/NAJY/Make_kirotoo/sim/.venv/bin/python branch_figs.py
레포는 읽기만. 출력: 이 폴더의 PNG 셋, 중간 조각은 ../chk/.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
import figkit as fk
import numpy as np
from PIL import Image
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle

REPO = "/home/kiro-ai/NAJY/Make_kirotoo"
HERE = os.path.dirname(os.path.abspath(__file__))
CHK = os.path.join(os.path.dirname(HERE), "chk")
os.makedirs(CHK, exist_ok=True)

W, H = 1600, 900
BLUE, BLUE_D, RED, ORG, GRAY = "#1f6fd1", "#124a96", "#b3261e", "#c4500f", "#555b61"


def canvas():
    fig = fk.figure(W, H)
    bg = fig.add_axes([0, 0, 1, 1])
    bg.set_xlim(0, W)
    bg.set_ylim(H, 0)
    bg.axis("off")
    return fig, bg


def T(bg, x, y, s, w="regular", size=22, color=fk.INK, **k):
    k.setdefault("va", "center")
    k.setdefault("ha", "center")
    return bg.text(x, y, s, fontproperties=fk.font(w, size), color=color, **k)


def title(bg, lines, size=22):
    for i, s in enumerate(lines):
        T(bg, 40, 48 + 56 * i, s, "bold", size, ha="left")


def trim(img, thr=245, pad=6):
    a = np.asarray(img.convert("RGB")).astype(int)
    m = (a < thr).any(axis=2)
    ys, xs = np.where(m)
    x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
    return img.crop((max(0, x0 - pad), max(0, y0 - pad), min(img.width, x1 + pad), min(img.height, y1 + pad)))


# ───────────── 그림 1: 판마다 몸 모양 ─────────────
def body():
    src = [
        # (라벨, 파일, 자를 상자, 한 줄 변화)
        ("v18 · 11-26", "out18/biped_v18_preview.png", (595, 0, 1170, 1287), ("발 모서리", "깎음")),
        ("v20 · 11-26", "out20/biped_v20_preview.png", (595, 0, 1170, 1286), ("고관절 롤 ·", "서보 17개")),
        ("v23 · 12-06", "out24/figures/before_after.png", (90, 110, 440, 930), ("고관절 간격", "36 mm")),
        ("v24 · 12-16", "out24/figures/before_after.png", (1160, 110, 1510, 930), ("부품 52", "→ 27개")),
    ]
    crops = []
    for lab, f, box, _ in src:
        im = trim(Image.open(os.path.join(REPO, f)).convert("RGB").crop(box))
        im.save(os.path.join(CHK, "crop_%s.png" % lab.split()[0]))
        crops.append(im)
    fig, bg = canvas()
    title(bg, ["키로 몸은 기능을 더하다가 부품을 절반으로", "줄이는 쪽으로 바뀌었습니다 [계산 · 렌더]"])
    ytop, ybot = 135, 585
    hh = ybot - ytop
    cx = [200, 600, 1000, 1400]
    for (lab, f, box, chg), im, x in zip(src, crops, cx):
        ww = im.width * hh / float(im.height)
        bg.imshow(np.asarray(im), extent=(x - ww / 2, x + ww / 2, ybot, ytop), aspect="auto", zorder=1)
        T(bg, x, 630, lab, "bold", 26)
        T(bg, x, 692, chg[0], "medium", 24, fk.INK)
        T(bg, x, 750, chg[1], "medium", 24, fk.INK)
    for x in (400, 800, 1200):
        bg.add_patch(FancyArrowPatch((x - 32, 360), (x + 32, 360), arrowstyle="-|>", mutation_scale=34, lw=5,
                                     color=BLUE, zorder=3))
    T(bg, 800, 840, "기능 더하기 → 부러진 곳 막기 → 부품 줄이기", "bold", 24, BLUE_D)
    bg.set_xlim(0, W)
    bg.set_ylim(H, 0)
    fk.save(fig, os.path.join(HERE, "branch_body.png"))


# ───────────── 그림 2: 서보 열 한계까지 필요한 감소 ─────────────
def servo():
    fig, bg = canvas()
    title(bg, ["몸 치수만으로는 서보 열 한계까지 토크를 못 줄여,", "걷고 쉬는 운용으로 풀었습니다 [계산]"])
    x0, per = 60, 27.0          # 0 % 의 x · 1 % 당 픽셀
    bars = [
        (["엉덩이 피치 걷기 토크를 열 한계 아래로", "내리려면 필요한 감소"], 44, ORG, 195),
        (["몸 치수 변형 13개를 다 묶은", "가장 좋은 경우"], 5, BLUE, 432),
    ]
    for lines, v, col, y in bars:
        for i, s in enumerate(lines):
            T(bg, x0, y + 30 * 0 + 52 * i, s, "medium", 24, fk.INK, ha="left")
        yb = y + 52 * len(lines) + 4
        bg.add_patch(FancyBboxPatch((x0, yb), v * per, 80, boxstyle="round,pad=0,rounding_size=14", fc=col, ec="none"))
        T(bg, x0 + v * per + 24, yb + 40, "%d %%" % v, "bold", 44, col if col != BLUE else BLUE_D, ha="left")
    # 가로축
    ya = 660
    bg.plot([x0, x0 + 50 * per], [ya, ya], color=fk.MUTED, lw=2)
    for t in (0, 10, 20, 30, 40, 50):
        bg.plot([x0 + t * per] * 2, [ya, ya + 10], color=fk.MUTED, lw=2)
        T(bg, x0 + t * per, ya + 36, "%d %%" % t, "medium", 18, fk.MUTED)
    T(bg, 800, 775, "→ 그래서 자세 · 운용으로: 4초 걷고 26초 쉬기", "bold", 28, BLUE_D)
    T(bg, 40, 862, "레포 sim/redesign/REDESIGN_TORQUE_STUDY.md · 열 한계 0.47 N·m 는 추정", "regular", 12, fk.MUTED, ha="left")
    bg.set_xlim(0, W)
    bg.set_ylim(H, 0)
    fk.save(fig, os.path.join(HERE, "branch_servo.png"))


# ───────────── 그림 3: 부러짐 → 고침 ─────────────
def printfig():
    fig, bg = canvas()
    title(bg, ["출력에서 부러질 때마다 고치다가, v24 에서 서포트가 필요", "없는 모양으로 다시 그렸습니다 [실물 출력 · 계산]"])
    items = [
        (135, "11-27", ["걸쇠 13개", "부러짐"], ["나사 ·", "접착으로"]),
        (395, "11-28", ["서포트 떼다", "부러짐"], ["서포트 자리", "메우기"]),
        (670, "12-01", ["나사 구멍", "막힘"], ["구멍 Ø2.7", "→ 3.2"]),
        (930, "12-07", ["목 요크 링", "부러짐"], ["링 r 12", "→ 16"]),
        (1320, "12-16", ["메워도 새 곳이", "나옴"], ["서포트 0 · 부품 27개로", "다시 그림"]),
    ]
    yl = 470
    bg.add_patch(FancyBboxPatch((1070, yl - 285), 510, 600, boxstyle="round,pad=0,rounding_size=24", fc=fk.PANEL, ec="none", zorder=0))
    bg.plot([40, 1560], [yl, yl], color=fk.MUTED, lw=4, zorder=1)
    bg.add_patch(FancyArrowPatch((1500, yl), (1568, yl), arrowstyle="-|>", mutation_scale=34, lw=4, color=fk.MUTED, zorder=1))
    for x, d, up, down in items:
        bg.add_patch(Circle((x, yl), 15, fc=BLUE, ec="white", lw=3, zorder=3))
        T(bg, x, yl - 52, d, "bold", 26, fk.INK)
        for i, s in enumerate(up):
            T(bg, x, yl - 190 + 54 * i, s, "medium", 22, RED)
        for i, s in enumerate(down):
            T(bg, x, yl + 78 + 56 * i, s, "bold", 22, BLUE_D)
    T(bg, 800, 830, "위 빨강: 부러진 곳    아래 파랑: 고친 방법", "regular", 22, fk.MUTED)
    bg.set_xlim(0, W)
    bg.set_ylim(H, 0)
    fk.save(fig, os.path.join(HERE, "branch_print.png"))


def small(name):
    p = os.path.join(HERE, name)
    im = Image.open(p)
    im.resize((360, int(round(im.height * 360.0 / im.width))), Image.LANCZOS).save(os.path.join(HERE, name[:-4] + "_360.png"))


if __name__ == "__main__":
    which = sys.argv[1:] or ["body", "servo", "print"]
    for w in which:
        {"body": body, "servo": servo, "print": printfig}[w]()
    for n in ("branch_body.png", "branch_servo.png", "branch_print.png"):
        if os.path.exists(os.path.join(HERE, n)):
            small(n)
