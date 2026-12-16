"""조립도(A3 가로, 1600 픽셀 PNG + 인쇄용 PDF): 1쪽 부품 18종, 2~6쪽 조립 걸음(steps_render.py 그림), 7쪽 나사 · 살 것 · 범위.
실행: python steps_render.py && python assembly_drawing_v24.py → ../out24/assembly_drawing/"""
import os, sys, json, numpy as np, trimesh
sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
import figkit as fk
from PIL import Image
from matplotlib.backends.backend_pdf import PdfPages
import model as M, render as RD, export_print as X
OUT = "../out24/assembly_drawing"; os.makedirs(OUT, exist_ok=True); ST = "/raid/kiro-ai/kiro_v24/steps"
KO = dict(leg_yaw="고관절 요", leg_roll="고관절 롤", leg_link="허벅지 = 정강이", leg_ankle="발목", foot_R="오른발", foot_L="왼발", pelvis="골반", hatch="배터리 문", tray="선반", chest="가슴", back_panel="등 문",
          deck="덱(윗판)", head_shell="머리 껍데기", face="얼굴(흰 판)", face_back="얼굴 뒤(남색 판)", ear="귀", arm_upper="위팔", arm_fore="아래팔 · 손", bushing_6805="베어링 대신 부시")
NOTE = {"오른다리 1": "서보 혼이 앞(+x)", "오른다리 2": "혼 나사는 홈 밖에서 앞뒤로", "오른다리 4": "한쪽 다리만 따로 작업대에서", "오른다리 5": "정강이와 같은 부품", "오른다리 8": "여기까지 좌우 다리를 따로 완성",
        "몸통 1": "베어링 먼저, 바깥 창으로 조임", "몸통 2R": "허브를 베어링에 에폭시", "몸통 3R": "요를 90° 돌려야 드라이버가 들어감", "몸통 4": "홈에 내려 끼움", "몸통 5": "문은 앞뒤 어느 쪽이든 맞음",
        "몸통 7": "강압기 · 자세 센서는 타이 · 양면테이프", "몸통 8": "옆에서 골반 턱으로", "몸통 9": "나사는 밑에서 위로 · 목 뒤 4개", "몸통 10": "옆에서 덱 블록으로", "오른팔 3": "어깨 혼은 바깥에서 조임", "몸통 11": "OpenCR 쪽 덮개",
        "머리 1": "얼굴을 달기 전에 머리 안에서", "머리 2": "남색 판을 얼굴 뒷면에 접착", "마지막 1": "목 서보 혼 · 아이들러", "마지막 2": "롤 서보 혼은 앞, 아이들러는 뒤", "몸통 6": "요 서보 아이들러가 구멍으로", "머리 3": "앞에서 귀퉁이 넷",
        "오른다리 3": "서보 혼이 바깥쪽 · 케이블은 옆 창으로", "오른다리 6": "왼 · 오른 무릎 모두 혼이 바깥쪽", "오른다리 7": "서보 혼이 바깥쪽(왼다리도 바깥)", "오른팔 1": "서보를 밑에서 밀어 넣음", "오른팔 2": "팔꿈치 혼이 바깥쪽, 오른팔은 왼팔을 반 바퀴 돌린 것"}
SCR = {"M2.5x8": "M2.5 × 8", "M2x5": "M2 × 5"}; WHERE = dict(servo="서보 몸", horn="혼", part="부품")


def put(fig, rect, img):
    """그림을 칸 안에 비율대로."""
    W, H = fig.get_size_inches(); x, y, w, h = rect; r = img.shape[1] / img.shape[0] / (w * W / (h * H))
    if r > 1: y += h * (1 - 1 / r) / 2; h /= r
    else: x += w * (1 - r) / 2; w *= r
    a = fig.add_axes([x, y, w, h]); a.imshow(img, interpolation="antialiased"); a.axis("off"); return a


def crop(im):
    a = np.asarray(im.convert("L")); b = np.argwhere(a < 250); (y0, x0), (y1, x1) = b.min(0), b.max(0); return np.asarray(im.convert("RGB"))[max(0, y0 - 4):y1 + 5, max(0, x0 - 4):x1 + 5]


def part_img(n, az=215, el=-32):
    m = M.load()["parts"][n].copy(); m.apply_transform(X.bed(n, m)); c = M.COLOR[n]; c = tuple(min(.90, v) for v in c)
    return crop(Image.fromarray(RD.shot([(m, c)], az=az, el=el, size=(900, 700), zoom=.8)))


def parts_page(title, sub):
    R = {r["part"]: r for r in json.load(open("../out24/PRINT_v4/parts.json"))}; G = {r["part"]: r["g_print"] for r in json.load(open("../out24/strength_time.json"))["v24"]}
    fig = fk.figure(1600, 1130); fig.text(.03, .955, title, fontsize=17, fontweight="bold", color=fk.INK); fig.text(.03, .925, sub, fontsize=11, color=fk.MUTED)
    ns = [n for g, d in X.GROUP.items() for n in d if n != "bushing_6805"]
    for k, n in enumerate(ns):
        c, r = k % 6, k // 6; x, y = .03 + c * .159, .63 - r * .302
        put(fig, (x, y + .065, .145, .205), part_img(n)); cnt = R[n]["count"]
        fig.text(x + .0725, y + .038, f"{KO[n]}  × {cnt}", ha="center", fontsize=12, fontweight="bold", color=fk.INK)
        fig.text(x + .0725, y + .014, " × ".join(f"{v:.0f}" for v in R[n]["size"]) + " mm", ha="center", fontsize=10, color=fk.MUTED)
        fig.text(x + .0725, y - .008, f"{G[n]:.0f} g", ha="center", fontsize=10, color=fk.MUTED)
    return fig


def step_pages():
    S = json.load(open(f"{ST}/steps.json")); out = []
    for p in range(0, len(S), 6):
        fig = fk.figure(1600, 1130); pg = p // 6 + 2
        fig.text(.03, .955, f"조립 걸음 {p + 1} – {min(p + 6, len(S))} / {len(S)}", fontsize=17, fontweight="bold", color=fk.INK)
        fig.text(.03, .925, "새로 넣는 것만 색, 앞에서 놓은 것은 회색, 빨강은 이번에 조이는 나사. 왼쪽 다리 · 팔은 같은 순서로 한 번 더.", fontsize=11, color=fk.MUTED); fig.text(.97, .955, f"{pg} / 7", ha="right", fontsize=11, color=fk.MUTED)
        for k, s in enumerate(S[p:p + 6]):
            c, r = k % 3, k // 3; x, y = .03 + c * .318, .475 - r * .455
            put(fig, (x, y + .075, .30, .335), np.asarray(Image.open(f"{ST}/{s['i']:02d}.png")))
            nm = s["name"].split(": ", 1); head = nm[0].replace("오른다리", "다리").replace("오른팔", "팔").replace("2R", "2").replace("3R", "3"); key = next((q for q in sorted(NOTE, key=len, reverse=True) if s["name"].startswith(q)), None)
            fig.text(x, y + .046, f"{p + k + 1}. {nm[1].replace('오른다리', '다리')}", fontsize=12, fontweight="bold", color=fk.INK)
            sc = " · ".join(f"{SCR[a.split('|')[0]]} 나사 {v}개({WHERE[a.split('|')[1]]})" for a, v in s["screws"].items()) or "나사 없음"
            fig.text(x, y + .020, f"{head}  |  {sc}", fontsize=10, color="#b3261e" if s["screws"] else fk.MUTED); fig.text(x, y - .004, NOTE.get(key, ""), fontsize=10, color=fk.MUTED)
        out.append(fig)
    return out


def table(fig, x, y, title, rows, cols, dy=.0285, w=.495):
    fig.text(x, y, title, fontsize=13, fontweight="bold", color=fk.INK); y -= .036
    for i, r in enumerate(rows):
        for cx, t in zip(cols, r): fig.text(x + cx, y, t, fontsize=10.5, fontweight="bold" if i == 0 else "regular", color=fk.INK)
        fig.add_artist(__import__("matplotlib").lines.Line2D([x, x + w], [y - .009] * 2, color=fk.GRID, lw=1)); y -= dy
    return y - .02


def last_page(n8, n5):
    fig = fk.figure(1600, 1130); fig.text(.03, .955, f"나사는 두 종류입니다 — M2.5 × 8 이 {n8}개, M2 × 5 가 {n5}개", fontsize=17, fontweight="bold", color=fk.INK); fig.text(.97, .955, "7 / 7", ha="right", fontsize=11, color=fk.MUTED)
    y = table(fig, .03, .885, "살 것 (로봇 한 대)", [("품목", "수", "쓰는 곳"), ("XL430-W250-T 서보 (있는 것)", "17", "모든 관절"), ("M2.5 × 8 태핑 나사", f"{n8} + 여유 15", "서보 몸 · 부품끼리"), ("M2 × 5 냄비머리 나사", f"{n5} + 여유 10", "서보 혼 · 아이들러 · 카메라"),
              ("베어링 6805 (25 × 37 × 7)", "2", "고관절 요 (없으면 부시 출력)"), ("고무 패드 Ø12 × 6", "10", "발바닥"), ("에폭시", "조금", "베어링 · 요 허브, 얼굴 뒤 판"), ("케이블 타이 2.5 mm", "20", "선 정리 · 강압기")], (0, .235, .33))
    y = table(fig, .03, y, "이제 안 사는 것", [("품목", "v3 수", "왜"), ("M2.5 × 10 · × 6, M2 × 6 나사", "54", "두 종류로 통일"), ("베어링 688 · 684", "4", "목은 서보가 바로, 귀는 나사로"), ("강철 축 Ø8 · Ø4, 핀", "4 + 핀", "어깨 · 귀 축 없앰"), ("자석 6 × 3", "8", "배터리 문을 나사로")], (0, .235, .33))
    y = table(fig, .55, .885, "구멍 지름 (작게 나오면 드릴로)", [("구멍", "파일", "드릴"), ("M2.5 지나는 구멍", "3.2", "3.0 – 3.2"), ("M2.5 박히는 구멍(출력물)", "2.2", "2.0 – 2.2"), ("M2 지나는 구멍", "2.4", "2.3 – 2.4"), ("M2 머리 자리", "4.8", "4.5 – 4.8"), ("M2 박히는 구멍(카메라)", "1.6", "1.5 – 1.6")], (0, .235, .31), w=.42)
    C = {(r["name"], r["joint"], "+" if r["dir"] > 0 else "-"): r["free"] for r in RANGE}; g = lambda j, s: f"{abs(C[('혼자', j, s)]):.0f}"
    table(fig, .55, y, "처음 닿는 각 (한 관절만 움직임, 계산)", [("관절", "v24", "v23", "쓰는 한계"), ("고관절 요 안 / 밖", f"{g('R_hip_yaw','-')} / {g('R_hip_yaw','+')}°", "17 / 52", "15 / 20"), ("고관절 롤 안 / 밖", f"{C[('혼자','R_hip_roll','+')]:.1f} / {abs(C[('혼자','R_hip_roll','-')]):.1f}°", "4.3 / 9.2", "2 / 25 (팔 들고)"),
          ("고관절 피치 − / +", f"{g('R_hip_pitch','-')} / {g('R_hip_pitch','+')}°", "118 / 115", "117 / 113"), ("무릎", f"{C[('혼자','R_knee','+')]:.1f}°", "117.6", "117"), ("발목 피치 − / +", f"{g('R_ankle_pitch','-')} / {g('R_ankle_pitch','+')}°", "83 / 30", "75 / 30"),
          ("발목 롤", f"± {C[('혼자','R_ankle_roll','+')]:.1f}°", "28", "20"), ("어깨 앞뒤", f"{g('R_arm_swing','-')} / {g('R_arm_swing','+')}°", "139 / 133", "110"), ("팔꿈치", f"± {g('R_elbow','+')}°", "143", "130"), ("머리 끄덕임 뒤 / 앞", f"{g('head_nod','-')} / {g('head_nod','+')}°", "20 / 28", "20 / 28")], (0, .16, .245, .325), w=.42)
    it = [(i[3], tuple(min(.86, v) for v in i[4])) for i in M.load()["items"]]
    for k, (az, t) in enumerate(((180, "앞"), (215, "비스듬히"), (270, "옆"), (0, "뒤"))):
        put(fig, (.05 + k * .23, .045, .20, .30), crop(Image.fromarray(RD.shot(it, az=az, el=-8, size=(1000, 1200), zoom=.9, bg=(1, 1, 1))))); fig.text(.15 + k * .23, .02, t, ha="center", fontsize=11, color=fk.MUTED)
    return fig


if __name__ == "__main__":
    ck = json.load(open("../out24/check_v24.json")); RANGE = ck["sweep"]
    cnt = {}; SC = M.screws()
    for n, _, _ in M.placements():
        for s in SC.get(n, []): cnt[s[0]] = cnt.get(s[0], 0) + 1
    figs = [parts_page("키로 v24 조립도 — 출력 부품은 18종 27개이고 모두 서포트 없이 뽑습니다", "판에 놓는 방향 그대로 그렸습니다. 이름 옆 숫자는 뽑을 개수, 크기는 판 위 가로 × 세로 × 높이, 무게는 벽 1.2 mm · 속 20 % 어림.")] + step_pages() + [last_page(cnt["M2.5x8"], cnt["M2x5"])]
    with PdfPages(f"{OUT}/kiro_v24_assembly.pdf") as pdf:
        for i, f in enumerate(figs, 1):
            f.text(.97, .955, "1 / 7", ha="right", fontsize=11, color=fk.MUTED) if i == 1 else None
            fk.save(f, f"{OUT}/kiro_v24_assembly_p{i}.png"); w = f.get_size_inches(); f.set_size_inches(16.54, 16.54 * w[1] / w[0]); [t.set_fontsize(t.get_fontsize() * 1.654) for t in f.texts]; pdf.savefig(f, dpi=220)
