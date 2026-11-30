"""다리 조립 완성 그림(현재 설계, 모든 관절 0°). usage (code_v17/): [NO_SHELL=1] ASM_CACHE=<dir> ../sim/.venv/bin/python ../print_tests/tools/leg_render.py <out.png>"""
import os, sys
sys.path.insert(0, os.getcwd())
import assembly_drawing21 as AD
import numpy as np
r, geom = AD.A20.setup_renderer()
plt, F = AD.A20.fonts()
from matplotlib import font_manager as fm
_F=os.path.expanduser("~/.local/share/fonts/NotoSansMonoCJKkr.otf"); fm.fontManager.addfont(_F); plt.rcParams["font.family"]=fm.FontProperties(fname=_F).get_name()
R = {n for _, ns in AD.LEG_STACK for n in ns} | {n for _, ns, _, _ in AD.LEG_BESIDE for n in ns}
names = {g[1] for g in geom}
L = set()
for n in R:
    for c in (n.replace("R_", "L_", 1), n.replace("_R_", "_L_"), n.replace("_R", "_L")):
        if c in names and c != n: L.add(c); break
if os.environ.get("NO_SHELL"):
    R = {n for n in R if "shell" not in n}; L = {n for n in L if "shell" not in n}
print("R", len(R & names), "L", len(L))
out = sys.argv[1]
views = [("both", R | L, 15, -35, "두 다리 · 앞 옆 위"), ("both_back", R | L, 15, 145, "두 다리 · 뒤 옆 위"),
         ("right_side", R, 5, -90, "오른 다리 · 옆"), ("right_front", R, 5, 0, "오른 다리 · 앞")]
fig, axs = plt.subplots(1, 4, figsize=(22, 9))
for ax, (tag, sel, el, az, title) in zip(axs, views):
    g = [x for x in geom if x[1] in sel]
    img, ids, pr = AD.do_render(r, g, el, az, 2.2, "legfull_" + tag + ("_ns" if os.environ.get("NO_SHELL") else ""))
    ax.imshow(img); ax.set_title(title, fontsize=13); ax.axis("off")
fig.suptitle("키토루 다리 조립 완성 (설계 a862b06 · 51bbca4 그대로, 모든 관절 0°) — 서보 XL430 6개씩" + (", 셸 뺌" if os.environ.get("NO_SHELL") else ", 흰 · 하늘색 = 셸"), fontsize=14)
plt.tight_layout(rect=[0, 0, 1, 0.94]); fig.savefig(out, dpi=110, facecolor="white"); print(out)
