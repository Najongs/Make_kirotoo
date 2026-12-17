"""접근 지도 시도별 작은 그림 네 장 (1600x900). 실행: CLAUDE_CONFIG_DIR=... python step_figs.py"""
import os, sys
sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
import figkit as fk
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyArrowPatch, Circle

OUT = os.path.dirname(os.path.abspath(__file__))
INK, MUTED = fk.INK, fk.MUTED
RED, GREEN, BLUE = "#b3261e", "#1b6e2e", "#1f5fa8"
GRAY, LGRAY, PLATE = "#9aa0a6", "#d5d8db", "#f2c46d"
W, H = 1600, 900


def base(title, rect=(0.03, 0.06, 0.94, 0.70), foot=None):
    fig = fk.figure(W, H)
    fig.suptitle(title, x=0.03, y=0.975, ha="left", va="top", fontsize=20, fontweight="bold",
                 color=INK, linespacing=1.3)
    ax = fig.add_axes(rect)
    if foot:
        fig.text(0.03, 0.015, foot, fontsize=14, color=MUTED, ha="left", va="bottom")
    return fig, ax


def canvas(ax, rect, dy=0.0):
    # 1 단위 = 100 픽셀, dy 만큼 그림을 위로 올린다
    ax.set_xlim(0, rect[2] * W / 100)
    ax.set_ylim(-dy, rect[3] * H / 100 - dy)
    ax.set_aspect("equal")
    ax.axis("off")


def txt(ax, x, y, s, size=26, color=INK, ha="center", va="center", bold=True, **kw):
    ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va,
            fontweight="bold" if bold else "normal", linespacing=1.2, **kw)


def arrow(ax, p, q, color=INK, lw=4, style="-|>", rad=0.0, ms=28):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=ms, lw=lw, color=color,
                                 connectionstyle="arc3,rad=%g" % rad, shrinkA=0, shrinkB=0))


def body_block(ax, x0, x1, y0, y1, step=0.14):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#e7e9eb", ec=INK, lw=2.5, zorder=2))
    y = y0 + step
    while y < y1 - 0.01:
        ax.plot([x0, x1], [y, y], color="#8a9096", lw=1.6, zorder=3)
        y += step


# ───────────── 그림 1 ─────────────
def fig1():
    rect = (0.03, 0.05, 0.94, 0.70)
    fig, ax = base("걸쇠 13개는 휨이 작았는데도(변형률 0.31–0.73 %, 기준 1.5 %)\n"
                   "층 사이가 벌어져 부러졌습니다 [계산 · 실물]", rect)
    canvas(ax, rect, 0.9)
    # 왼쪽: 층 몸통 + 세로 걸쇠 팔
    body_block(ax, 0.3, 5.5, 0.3, 1.5)
    ax.add_patch(Rectangle((3.4, 1.5), 0.55, 2.5, fc=PLATE, ec=INK, lw=2.5, zorder=4))
    for y in [1.5 + 0.14 * k for k in range(1, 18)]:
        ax.plot([3.4, 3.95], [y, y], color="#b88a2a", lw=1.2, zorder=5)
    # 팔뿌리 왼쪽(인장 쪽) 층 사이 틈
    ax.add_patch(Polygon([(3.4, 1.22), (1.7, 1.40), (1.7, 1.04)], fc=RED, ec=RED, lw=1, zorder=6))
    # 휘는 화살표
    arrow(ax, (4.15, 3.95), (5.35, 3.25), color=BLUE, lw=5, rad=-0.35)
    txt(ax, 5.7, 4.0, "휨", 26, BLUE)
    txt(ax, 1.9, 3.5, "층 사이가\n벌어짐", 28, RED)
    arrow(ax, (1.9, 2.6), (2.0, 1.45), color=RED, lw=4)
    # 가운데 화살표
    arrow(ax, (6.2, 2.2), (7.7, 2.2), color=INK, lw=7, ms=45)
    # 오른쪽: 같은 판 + 나사 하나
    body_block(ax, 8.1, 13.3, 0.3, 1.5)
    ax.add_patch(Rectangle((8.7, 1.5), 4.0, 0.55, fc=PLATE, ec=INK, lw=2.5, zorder=4))
    ax.add_patch(Rectangle((10.55, 0.45), 0.3, 1.6, fc="#4a4f55", ec=INK, lw=1.5, zorder=6))
    ax.add_patch(Rectangle((10.3, 2.05), 0.8, 0.28, fc="#4a4f55", ec=INK, lw=1.5, zorder=6))
    txt(ax, 10.7, 3.4, "나사로", 30, GREEN)
    fk.save(fig, os.path.join(OUT, "step_snap_layers.png"))
    plt.close(fig)


# ───────────── 그림 2 ─────────────
def fig2():
    rect = (0.03, 0.08, 0.94, 0.68)
    DY = 0.6
    fig, ax = base("서보를 겉 상자로만 그려 혼 가운데 돌기(Ø8 · 1.9 mm)를 놓쳤고,\n"
                   "판에 Ø9 구멍을 내 닿게 했습니다 [공식 STEP 대조]", rect,
                   foot="공식 서보 STEP 으로 맞춰 보고 찾음")
    canvas(ax, rect, DY)

    def horn(cx):
        ax.add_patch(Rectangle((cx - 3.1, 1.0), 6.2, 0.5, fc=GRAY, ec=INK, lw=2.5, zorder=2))
        ax.add_patch(Rectangle((cx - 1.2, 1.5), 2.4, 0.57, fc="#6e747a", ec=INK, lw=2.5, zorder=3))

    # 전
    cx = 3.7
    horn(cx)
    ax.add_patch(Rectangle((cx - 3.1, 2.07), 6.2, 0.75, fc=PLATE, ec=INK, lw=2.5, zorder=4))
    for sx in (-1, 1):
        x0 = cx + (1.2 if sx > 0 else -3.1)
        ax.add_patch(Rectangle((x0, 1.5), 1.9, 0.57, fc=RED, ec=RED, zorder=3))
    txt(ax, cx, 4.7, "전", 32, INK)
    txt(ax, cx, 3.9, "1.9 mm 뜸", 28, RED)
    txt(ax, cx, 0.35, "돌기 Ø8", 26, INK)
    arrow(ax, (cx, 0.7), (cx, 1.55), color=INK, lw=3, ms=22)
    # 후
    cx = 11.3
    horn(cx)
    for sx in (-1, 1):
        x0 = cx + (1.35 if sx > 0 else -3.1)
        wd = 1.75
        ax.add_patch(Rectangle((x0, 1.5), wd, 0.75, fc=PLATE, ec=INK, lw=2.5, zorder=4))
    ax.plot([cx - 3.1, cx - 1.35], [1.5, 1.5], color=GREEN, lw=7, zorder=5, solid_capstyle="butt")
    ax.plot([cx + 1.35, cx + 3.1], [1.5, 1.5], color=GREEN, lw=7, zorder=5, solid_capstyle="butt")
    txt(ax, cx, 4.7, "후", 32, INK)
    txt(ax, cx, 3.9, "닿음", 28, GREEN)
    arrow(ax, (cx - 1.35, 2.62), (cx + 1.35, 2.62), color=INK, lw=3, style="<|-|>", ms=22)
    txt(ax, cx, 3.18, "구멍 Ø9", 26, INK)
    ax.plot([7.5, 7.5], [0.3, 5.0], color="#c9cdd1", lw=2)
    fk.save(fig, os.path.join(OUT, "step_horn_boss.png"))
    plt.close(fig)


# ───────────── 그림 3 ─────────────
def fig3():
    rect = (0.05, 0.20, 0.90, 0.54)
    fig, ax = base("쉴 때 무릎을 펴면 무릎 서보 열이 2.6–3.5 W 에서\n"
                   "0.15–0.20 W 로 줄어듭니다 [시뮬 부하 + 열 추정]", rect)
    ax.set_xlim(0, 4.0)
    ax.set_ylim(-0.6, 4.0)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.set_yticks([])
    ax.set_xticks([0, 1, 2, 3, 4])
    ax.tick_params(axis="x", labelsize=22, length=6)
    ax.set_xlabel("무릎 서보 하나의 열 (와트, W)", fontsize=24, color=INK)
    ax.barh([3.3], [3.5], height=0.9, color=RED, zorder=2)
    ax.barh([0.7], [0.20], height=0.9, color=GREEN, zorder=2)
    ax.text(0.05, 4.2, "웅크린 채 쉬기", fontsize=28, fontweight="bold", color=INK, va="bottom", ha="left")
    ax.text(0.05, 1.5, "무릎 펴고 쉬기", fontsize=28, fontweight="bold", color=INK, va="bottom", ha="left")
    ax.text(3.45, 3.3, "2.6–3.5 W", fontsize=34, fontweight="bold", color="white", va="center", ha="right", zorder=5)
    ax.text(0.34, 0.7, "0.15–0.20 W", fontsize=34, fontweight="bold", color=GREEN, va="center", ha="left")
    ax.set_ylim(-0.1, 4.9)
    fk.save(fig, os.path.join(OUT, "step_knee_rest.png"))
    plt.close(fig)


# ───────────── 그림 4 ─────────────
def fig4():
    rect = (0.17, 0.05, 0.79, 0.64)
    fig, ax = base("고관절 간격을 줄인 이득은 계산(−7 %)보다\n학습한 걷기에서 작았습니다(−2 %) [계산 · 시뮬]", rect)
    ax.set_xlim(-0.6, 1.6)
    ax.set_ylim(-9.6, 1.0)
    for s in ("bottom", "right", "top"):
        ax.spines[s].set_visible(False)
    ax.set_xticks([])
    ax.axhline(0, color=INK, lw=3, zorder=4)
    ax.set_yticks([-8, -6, -4, -2, 0])
    ax.set_yticklabels(["−8", "−6", "−4", "−2", "0"])
    ax.tick_params(axis="y", labelsize=22)
    ax.set_ylabel("엉덩이 롤 부담 변화 (%)", fontsize=24, color=INK)
    ax.bar([0, 1], [-7, -2], width=0.55, color=[BLUE, RED], zorder=2)
    ax.text(0, -7.35, "−7 %", fontsize=34, fontweight="bold", color=BLUE, ha="center", va="top")
    ax.text(1, -3.0, "−2 %", fontsize=34, fontweight="bold", color=RED, ha="center", va="top")
    ax.scatter([0.88, 1.12], [-1.6, -2.5], s=420, color="white", edgecolor=INK, linewidth=3, zorder=5)
    ax.text(1.0, -5.0, "두 시드\n−1.6 · −2.5 %", fontsize=22, color=INK, ha="center", va="top")
    ax.text(0, 0.35, "설계 계산", fontsize=28, fontweight="bold", color=INK, ha="center", va="bottom")
    ax.text(1, 0.35, "학습한 걷기 정책", fontsize=28, fontweight="bold", color=INK, ha="center", va="bottom")
    fk.save(fig, os.path.join(OUT, "step_calc_vs_policy.png"))
    plt.close(fig)


if __name__ == "__main__":
    for f in (fig1, fig2, fig3, fig4):
        f()
    from PIL import Image
    for n in ("step_snap_layers", "step_horn_boss", "step_knee_rest", "step_calc_vs_policy"):
        im = Image.open(os.path.join(OUT, n + ".png"))
        print(n, im.size)
        im.resize((360, round(360 * im.size[1] / im.size[0])), Image.LANCZOS).save(os.path.join(OUT, n + "_360.png"))
