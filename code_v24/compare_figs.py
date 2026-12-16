"""v3(v23) 대 v24 그림 셋 → ../out24/figures/: before_after.png · parts_flat.png · exploded.png. v3 는 STL · kitoru_v23.xml 을 읽기만 한다."""
import os, sys, json, glob, numpy as np, trimesh
sys.path.insert(0, os.path.join(os.environ.get("CLAUDE_CONFIG_DIR", os.path.expanduser("~/.claude")), "bin"))
import figkit as fk
from PIL import Image
import model as M, render as RD, export_print as X
from assembly_drawing_v24 import crop, put, KO
OUT = "../out24/figures"; V3 = "/home/kiro-ai/NAJY/Make_kirotoo/out20/PRINT_v3"; CAP = lambda c: tuple(min(.86, float(v)) for v in c[:3])


def v23():
    import mujoco
    m = mujoco.MjModel.from_xml_path("../sim/model/kitoru_v23.xml"); d = mujoco.MjData(m); mujoco.mj_forward(m, d); out = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_contype[g] or m.mesh(m.geom_dataid[g]).name.startswith('col_'): continue
        i = m.geom_dataid[g]; a, n = m.mesh_vertadr[i], m.mesh_vertnum[i]; f, k = m.mesh_faceadr[i], m.mesh_facenum[i]
        T = np.eye(4); T[:3, :3] = d.geom_xmat[g].reshape(3, 3); T[:3, 3] = d.geom_xpos[g]
        t = trimesh.Trimesh(m.mesh_vert[a:a + n], m.mesh_face[f:f + k], process=False); t.apply_transform(T); t.apply_scale(1000)
        c = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]; out.append((t, CAP(c)))
    z = min(t.bounds[0][2] for t, _ in out); [t.apply_translation([0, 0, -80 - z]) for t, _ in out]; return out


def before_after():
    A, B = v23(), [(i[3], CAP(i[4])) for i in M.load()["items"]]; kw = dict(az=212, el=-8, size=(900, 1300), look=np.array([0, 0, 236.5]), extent=345)
    ia, ib = [np.asarray(Image.fromarray(RD.shot(x, **kw)).convert("RGB")) for x in (A, B)]
    y = [np.argwhere((i.min(2) < 250).any(1)).ravel() for i in (ia, ib)]; print("그림 높이 픽셀", [int(v.max() - v.min()) for v in y])
    y0, y1 = min(v.min() for v in y), max(v.max() for v in y); x = [np.argwhere((i.min(2) < 250).any(0)).ravel() for i in (ia, ib)]; x0, x1 = min(v.min() for v in x), max(v.max() for v in x)
    ia, ib = ia[y0 - 4:y1 + 5, x0 - 4:x1 + 5], ib[y0 - 4:y1 + 5, x0 - 4:x1 + 5]
    S = json.load(open("../out24/strength_time.json"))["total"]
    R = [("뽑을 부품", "52개", "27개"), ("서포트 필요한 부품", "17개", "0개"), ("나사 종류", "5종", "2종"), ("나사 수", "254개", "252개"), ("조립 걸음", "56", "41"), ("출력 시간", f"{S['v3']['hours']:.0f} 시간", f"{S['v24']['hours']:.0f} 시간"), ("로봇 무게", "3.53 kg", "3.27 kg"), ("키", "633 mm", "633 mm")]
    fig = fk.figure(1600, 1000); fig.text(.03, .945, "새 설계 v24 는 부품을 52개에서 27개로 줄이고 서포트를 없앴습니다", fontsize=18, fontweight="bold", color=fk.INK)
    fig.text(.03, .035, "조립 걸음은 좌우를 따로 셈. 부품 수는 베어링 대신 쓰는 부시를 뺀 값. 무게와 출력 시간은 같은 식으로 계산한 어림이고, 실물은 아직 뽑지 않았습니다.", fontsize=10.5, color=fk.MUTED)
    put(fig, (.02, .09, .29, .78), ia); put(fig, (.69, .09, .29, .78), ib); X0 = (.335, .555, .665)
    for xx, t in ((X0[1], "지금 v3"), (X0[2], "새 v24")): fig.text(xx, .80, t, ha="right", fontsize=13, fontweight="bold", color=fk.INK)
    for k, (a, b, c) in enumerate(R):
        yy = .735 - k * .078; hot = b != c and k != 3
        fig.text(X0[0], yy, a, fontsize=13, color=fk.INK); fig.text(X0[1], yy, b, ha="right", fontsize=13, color=fk.MUTED); fig.text(X0[2], yy, c, ha="right", fontsize=13, fontweight="bold" if hot else "regular", color=fk.INK)
        fig.add_artist(__import__("matplotlib").lines.Line2D([X0[0], X0[2]], [yy - .025] * 2, color=fk.GRID, lw=1))
    fk.save(fig, f"{OUT}/before_after.png")


def pack(ms, W, gap=9):
    """긴 쪽을 세로로 세워 줄마다 채운다. 위에서 본 크기."""
    its = []
    for m, c, *_ in ms:
        m = m.copy(); e = m.extents
        if e[0] > e[1]: m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
        its.append((m, c))
    its.sort(key=lambda t: -t[0].extents[1]); x = y = h = 0; out = []
    for m, c in its:
        e = m.extents
        if x + e[0] > W: x, y, h = 0, y + h + gap, 0
        m.apply_translation([x - m.bounds[0][0], -y - m.bounds[1][1], -m.bounds[0][2]]); out.append((m, c)); x += e[0] + gap; h = max(h, e[1])
    return out, y + h


def flat():
    need = {r["part"] for r in json.load(open("../out24/support_v3.json")) if r["support"]}; RED, G = (.80, .22, .16), (.55, .66, .78); W = 1500
    A = [(trimesh.load(f, force="mesh"), RED if os.path.basename(f)[:-4] in need else G) for f in sorted(glob.glob(V3 + "/[1-4]*/*.stl"))]; B = []
    for g, d in X.GROUP.items():
        for n in d:
            if n == "bushing_6805": continue
            f = glob.glob(f"../out24/PRINT_v4/*/{n}_x*.stl")[0]; c = int(f[:-4].rsplit("_x", 1)[1]); B += [(trimesh.load(f, force="mesh"), G)] * c
    nA, nB, nr = len(A), len(B), sum(c == RED for _, c in A); print(nA, nB, "서포트", nr); (A, hA), (B, hB) = pack(A, W), pack(B, W); im = []
    for I, h in ((A, hA), (B, hB)):
        im.append(topdown(I, W, h))
    tot = hA + hB; H = int(1500 * tot / W) + 260; fig = fk.figure(1600, H); u = 1500 / W / H
    fig.text(.03, 1 - 45 / H, f"뽑을 것이 {nA}개에서 {nB}개로 줄고, 서포트가 필요한 빨간 부품이 없어졌습니다", fontsize=17, fontweight="bold", color=fk.INK)
    y = 1 - 100 / H; fig.text(.03, y, f"지금 v3 — {nA}개 (빨강: 서포트를 깔아야 하는 {nr}개)", fontsize=13, fontweight="bold", color=fk.INK); y -= 22 / H + hA * u
    a = fig.add_axes([.03, y, .9375, hA * u]); a.imshow(im[0]); a.axis("off"); y -= 48 / H; fig.text(.03, y, f"새 v24 — {nB}개 (모두 서포트 없음)", fontsize=13, fontweight="bold", color=fk.INK); y -= 22 / H + hB * u
    a = fig.add_axes([.03, y, .9375, hB * u]); a.imshow(im[1]); a.axis("off"); fig.text(.03, 16 / H, "둘 다 같은 축척, 출력 판에 놓는 방향을 위에서 본 모습. 부품 목록과 서포트 여부는 STL 에서 계산했습니다(아래를 45° 넘게 보는 면).", fontsize=10.5, color=fk.MUTED)
    fk.save(fig, f"{OUT}/parts_flat.png")


def topdown(I, W, h, s=2):
    """정사영으로 위에서 내려다본 그림(픽셀/mm = s): 높이맵 + 법선 음영."""
    nx, ny = int(W * s), int(h * s) + 2; Z = np.full(nx * ny, -1.0); C = np.ones((nx * ny, 3)); L = np.array([-.35, .45, .82]); L /= np.linalg.norm(L)
    for m, c in I:
        k = min(1500000, int(m.area * 14)); p, f = trimesh.sample.sample_surface(m, k, seed=0); n = m.face_normals[f]; up = n[:, 2] > .02; p, n = p[up], n[up]
        ix, iy = np.clip((p[:, 0] * s).astype(int), 0, nx - 1), np.clip((-p[:, 1] * s).astype(int), 0, ny - 1); q = iy * nx + ix; o = np.argsort(p[:, 2]); q, n, z = q[o], n[o], p[o, 2]
        Z[q] = z; hh = m.bounds[1][2]; C[q] = np.clip(np.array(c)[None] * (.45 + .62 * np.clip(n @ L, 0, 1) + .10 * (z / max(hh, 1) - .5))[:, None], 0, 1)
    from scipy import ndimage
    C = C.reshape(ny, nx, 3); Z = Z.reshape(ny, nx); on = Z >= 0; full = ndimage.binary_closing(on, np.ones((3, 3)), iterations=1); j = ndimage.distance_transform_edt(~on, return_indices=True)[1]
    C = np.where(full[..., None], C[j[0], j[1]], 1.0); return (np.stack([ndimage.median_filter(C[..., k], 3) for k in range(3)], -1) * 255).astype(np.uint8)


LEGZ = dict(leg_yaw=-40, hip_roll=-72, leg_roll=-105, hip_pitch=-140, knee=-212, ankle_pitch=-284, leg_ankle=-320, ankle_roll=-352, foot=-385)


def shift(i):
    """조립 반대 방향으로 벌리는 거리(mm). 혼 · 아이들러는 자기 서보와 같이."""
    link, n = i[0], i[1]; y = -1 if ("_R" in n or link.startswith("R_") or (n == "ear" and i[3].centroid[1] < 0)) else 1
    if n.startswith(("foot", "pad_")): return 0, y * 38, LEGZ["foot"]
    if n == "leg_link": return 0, y * 38, -176 if link.endswith("thigh") else -248
    if n in LEGZ: return 0, y * 38, LEGZ[n]
    for k in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"):
        if n.endswith(k): return 0, y * 38, LEGZ[k]
    if n.endswith("hip_yaw"): return 0, 0, 45
    if n == "arm_upper": return 0, y * 75, 110
    if n.endswith("elbow"): return 0, y * 75, 70
    if n == "arm_fore": return 0, y * 75, 30
    if n.endswith("arm_swing"): return 0, y * 8, 265
    if n.endswith("head_nod"): return 0, 0, 265
    if n == "ear": return 0, y * 50, 350
    if n in ("face", "face_back"): return (110 if n == "face" else 62), 0, 350
    return dict(pelvis=(0, 0, 0), hatch=(0, 0, -95), battery_motor=(0, 0, -50), tray=(0, 0, 95), jetson=(0, 0, 130), jetson_fan=(0, 0, 130), chest=(0, 0, 170), back_panel=(-110, 0, 170), deck=(0, 0, 225), head_shell=(0, 0, 350), bearing_6805_R=(0, 0, -20), bearing_6805_L=(0, 0, -20)).get(n)


def exploded():
    its, who = [], []
    for i in M.load()["items"]:
        d = shift(i)
        if d is None: continue
        m = i[3].copy(); m.apply_translation(d); its.append((m, CAP(i[4]))); who.append((i[1], i[0]))
    B = np.array([m.bounds for m, _ in its]); lo, hi = B[:, 0].min(0), B[:, 1].max(0); kw = dict(az=222, el=-10, size=(1400, 1800), look=(lo + hi) / 2, extent=(hi[2] - lo[2]) / 2 * 1.14)
    img = RD.shot(its, **kw); mask = np.argwhere(img.min(2) < 250); (r0, c0), (r1, c1) = mask.min(0), mask.max(0); img = img[r0:r1 + 1, c0:c1 + 1]
    H, Wf = 1600, 1280; h = 1430; sc = h / img.shape[0]; w = img.shape[1] * sc; left, top = (Wf - w) / 2, 105
    fig = fk.figure(Wf, H); ax = fig.add_axes([left / Wf, 1 - (top + h) / H, w / Wf, h / H]); ax.imshow(img, interpolation="antialiased"); ax.axis("off")
    fig.text(.03, 1 - 48 / H, "v24 는 발만 빼고 좌우가 같은 부품, 허벅지와 정강이도 같습니다", fontsize=16, fontweight="bold", color=fk.INK)
    fig.text(.03, 22 / H, "조립 반대 방향으로 벌린 계산 그림. 검정은 서보(XL430), 초록은 전자 부품, 나사는 뺐습니다.", fontsize=10.5, color=fk.MUTED)
    # (부품, 링크 앞부분, 왼쪽 여백?, 글)
    L = [("head_shell", "head", 1, "머리 껍데기 × 1"), ("ear", "head", 1, "귀 × 2"), ("deck", "torso", 1, "덱 × 1"), ("chest", "torso", 1, "가슴 × 1"), ("arm_upper", "R_", 1, "위팔 × 2 (좌우 같음)"), ("arm_fore", "R_", 1, "아래팔 · 손 × 2 (좌우 같음)"), ("tray", "torso", 1, "선반 × 1"), ("pelvis", "torso", 1, "골반 × 1"),
         ("leg_yaw", "R_", 1, "고관절 요 × 2 (좌우 같음)"), ("leg_roll", "R_", 1, "고관절 롤 × 2 (좌우 같음)"), ("leg_link", "R_thigh", 1, "허벅지 × 2"), ("leg_link", "R_shank", 1, "정강이 × 2 (허벅지와 같음)"), ("leg_ankle", "R_", 1, "발목 × 2 (좌우 같음)"), ("foot_R", "R_", 1, "발 × 2 (거울 한 쌍)"),
         ("face", "head", 0, "얼굴 흰 판 × 1"), ("face_back", "head", 0, "얼굴 뒤 남색 판 × 1"), ("back_panel", "torso", 0, "등 문 × 1"), ("hatch", "torso", 0, "배터리 문 × 1")]
    def at(n, l):
        ks = [k for k, (a, b) in enumerate(who) if a == n and b.startswith(l)]; best = None
        for k in ks[:1]:
            col = [(m, (1, 1, 1)) if j != k else (m, (1, 0, 0)) for j, (m, _) in enumerate(its)]; q = RD.shot(col, **kw).astype(int); hit = np.argwhere((q[..., 0] - q[..., 1] > 60))
            c = np.median(hit, 0); best = hit[np.abs(hit - c).sum(1).argmin()]
        return left + (best[1] - c0) * sc, top + (best[0] - r0) * sc
    P = [(at(n, l), s, t) for n, l, s, t in L]; mid = Wf / 2
    # 보이는 쪽에 이름표: 점이 가운데보다 왼쪽이면 왼쪽 여백
    for side in (0, 1):
        S = sorted([(p, t) for p, s, t in P if (p[0] < mid) == (side == 0)], key=lambda v: v[0][1]); ys = []
        for (p, t) in S: ys.append(max(p[1], ys[-1] + 42 if ys else 0))
        for (p, t), y in zip(S, ys):
            xt = 38 if side == 0 else Wf - 38; tw = 24 * sum(1 if ord(ch) > 0x3000 else .55 for ch in t) + 14; xe = xt + tw if side == 0 else xt - tw
            fig.text(xt / Wf, 1 - y / H, t, ha="left" if side == 0 else "right", va="center", fontsize=12, color=fk.INK)
            fig.add_artist(__import__("matplotlib").lines.Line2D([xe / Wf, p[0] / Wf], [1 - y / H, 1 - p[1] / H], color=fk.MUTED, lw=1)); fig.add_artist(__import__("matplotlib").lines.Line2D([p[0] / Wf], [1 - p[1] / H], marker="o", ms=5, color=fk.INK, mec="white", mew=1))
    fk.save(fig, f"{OUT}/exploded.png")


if __name__ == "__main__":
    w = sys.argv[1:] or ["before_after", "flat", "exploded"]; [globals()[k]() for k in w]
