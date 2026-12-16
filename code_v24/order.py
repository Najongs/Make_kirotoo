"""조립 순서대로 ① 끼우는 길(들어오는 쪽으로 2 mm 씩 60 mm 물러 보며 겹침) ② 나사마다 드라이버 길(M2.5 는 Ø6 × 60, M2 는 Ø4 × 60)을 본다.
검사할 때는 그 걸음까지 놓인 것만 있다고 본다. 결과 out24/order_v24.json — 조립도 · 나사 표가 이 파일을 쓴다."""
import json, sys, numpy as np, trimesh
from concurrent.futures import ProcessPoolExecutor
import model as M
IT = {f"{i[0]}/{i[1]}": i for i in M.load()["items"] if i[2] != "rubber"}
SCR = M.screws(); PL = {}
for n, ln, T in M.placements(): PL[f"{ln}/{n}"] = (n, T)


def scr(key, want):
    """부품 key 의 나사(세계 좌표) 가운데 상대가 want 로 시작하는 것."""
    n, T = PL[key]; out = []
    for k, p, d, mate in SCR.get(n, []):
        if mate.startswith(want): out.append((k, trimesh.transform_points([p], T)[0], T[:3, :3] @ np.array(d, float), mate))
    return out


def sv(j):
    b, h, _ = M.servo_frames()[j]; return [f"{b}/servo_{j}", f"{h}/horn_{j}", f"{h}/idler_{j}"]


def seq():
    """(묶음, 걸음 이름, 더하는 것, 물러나는 방향, [(부품, 상대)], 관절 자세). 묶음 이름이 '+x' 로 시작하면 그 묶음을 통째로 더함."""
    Q = []
    for S in "RL":
        s = -1 if S == "R" else 1; K = "오른" if S == "R" else "왼"; g = f"leg{S}"; a = f"foot{S}"
        al, sh, th, rl, ft = f"{S}_ankle_link/leg_ankle", f"{S}_shank/leg_link", f"{S}_thigh/leg_link", f"{S}_hip_roll_link/leg_roll", f"{S}_foot/foot_{S}"
        Q += [(a, f"{K}다리 1: 발목 부품에 발목 롤 서보", [al] + sv(f"{S}_ankle_roll"), (0, 0, -1), [(al, "servo")], {}, [al]),
              (a, f"{K}다리 2: 발", [ft], (0, 0, -1), [(ft, "horn")], {}, None),
              (g, f"{K}다리 3: 정강이에 발목 피치 서보", [sh] + sv(f"{S}_ankle_pitch"), (0, 0, -1), [(sh, "servo")], {}, [sh]),
              (g, f"{K}다리 4: 발목 묶음", ["+" + a], (-1, 0, 0), [(al, "horn")], {}, None),
              (g + "t", f"{K}다리 5: 허벅지에 무릎 서보", [th] + sv(f"{S}_knee"), (0, 0, -1), [(th, "servo")], {}, [th]),
              (g + "t", f"{K}다리 6: 정강이 묶음", ["+" + g], (0, 0, -1), [(sh, "horn")], {}, None),
              (g + "r", f"{K}다리 7: 고관절 롤 부품에 피치 서보", [rl] + sv(f"{S}_hip_pitch"), (0, 0, -1), [(rl, "servo")], {}, [rl]),
              (g + "r", f"{K}다리 8: 허벅지 묶음", ["+" + g + "t"], (0, 0, -1), [(th, "horn")], {}, None)]
    t = lambda *n: [f"torso/{x}" for x in n]
    Q += [("body", "몸통 1: 골반에 베어링 · 요 서보 둘", t("pelvis", "bearing_6805_R", "bearing_6805_L") + sv("R_hip_yaw") + sv("L_hip_yaw"), (0, 0, 1),
           [("torso/pelvis", "servo")], {}, t("pelvis", "bearing_6805_R", "bearing_6805_L"))]
    for S in "RL":
        y = f"{S}_hip_yaw_link/leg_yaw"
        Q += [("body", f"몸통 2{S}: 요 부품을 밑에서", [y], (0, 0, -1), [(y, "horn")], {}, None),
              ("body", f"몸통 3{S}: 요 부품에 롤 서보(90° 돌려서)", sv(f"{S}_hip_roll"), (0, 0, -1), [(y, "servo")], {f"{S}_hip_yaw": 90}, None)]
    Q += [("body", "몸통 4: OpenCR · 2S 배터리", t("opencr", "opencr_ttl", "battery_2s"), (0, 0, 1), [], {}, None),
          ("body", "몸통 5: 모터 배터리 · 배터리 문(밑에서)", t("battery_motor", "hatch"), (0, 0, -1), [("torso/hatch", "part")], {}, None),
          ("body", "몸통 6: 선반", t("tray"), (0, 0, 1), [("torso/tray", "part")], {}, None),
          ("body", "몸통 7: 젯슨 · 강압기 · 자세 센서", t("jetson", "jetson_fan", "imu", "buck"), (0, 0, 1), [("torso/tray", "elec")], {}, None),
          ("body", "몸통 8: 가슴", t("chest"), (0, 0, 1), [("torso/pelvis", "part")], {}, None),
          ("deck", "몸통 9: 덱에 어깨 · 목 서보 · 스위치", t("deck") + [x for j in ("R_arm_swing", "L_arm_swing", "head_nod") for x in sv(j)] + t("switch_main", "switch_jetson", "dc_jack"), None,
           [("torso/deck", "servo")], {}, None),
          ("body", "몸통 10: 덱 묶음", ["+deck"], (0, 0, 1), [("torso/chest", "part")], {}, None)]
    for S in "RL":
        u, f = f"{S}_arm/arm_upper", f"{S}_forearm/arm_fore"; s = -1 if S == "R" else 1; K = "오른" if S == "R" else "왼"
        Q += [(f"arm{S}", f"{K}팔 1: 위팔에 팔꿈치 서보", [u] + sv(f"{S}_elbow"), (0, 0, -1), [(u, "servo")], {}, [u]),
              (f"arm{S}", f"{K}팔 2: 아래팔", [f], (0, 0, -1), [(f, "horn")], {}, None),
              ("body", f"{K}팔 3: 팔 묶음을 어깨 혼에", [f"+arm{S}"], (0, s, 0), [(u, "horn")], {}, None)]
    h = lambda *n: [f"head/{x}" for x in n]
    Q += [("body", "몸통 11: 등 문", t("back_panel"), (-1, 0, 0), [("torso/back_panel", "part")], {}, None),
          ("head", "머리 1: 귀 둘(머리 안에서)", h("head_shell") + ["head/ear", "head/ear#2"], None, [("head/head_shell", "part")], {}, None),
          ("fb", "머리 2: 남색 판에 카메라 · 마이크 · 스피커", h("face_back", "camera", "mic", "speaker"), (-1, 0, 0), [("head/face_back", "elec")], {}, h("face_back")),
          ("head", "머리 3: 얼굴(남색 판을 붙인 채)", h("face") + ["+fb"], (1, 0, 0), [("head/face", "part")], {}, None),
          ("body", "마지막 1: 머리 묶음", ["+head"], (0, 0, 1), [("head/head_shell", "horn")], {}, None)]
    for k, S in enumerate("RL"):
        Q.append(("body", f"마지막 {k + 2}: {'오른' if S == 'R' else '왼'}다리 묶음", [f"+leg{S}r"], (0, 0, -1), [(f"{S}_hip_roll_link/leg_roll", "horn")], {}, None))
    return Q


def vol(a, b):
    la, ha = a.bounds; lb, hb = b.bounds
    if (la > hb - .01).any() or (lb > ha - .01).any(): return 0.0
    return float(trimesh.boolean.intersection([a, b], engine="manifold").volume)


def mesh(k, q):
    m = IT[k][3]
    if q: m = m.copy(); m.apply_transform(M.pose(IT[k][0], q))
    return m


def run(st):
    name, base, add, d, screws, q = st; bad = []; ns = []
    B = [(k, mesh(k, {})) for k in base]
    if d is not None and B:
        A = [(k, mesh(k, {})) for k in add]; d = np.array(d, float)
        for t in np.arange(0, 61, 2.0):
            for ka, a in A:
                a2 = a.copy(); a2.apply_translation(d * t)
                for kb, b in B:
                    if IT[ka][2] != "print" and IT[kb][2] != "print": continue
                    v = vol(a2, b)
                    if v > 0.5: bad.append((float(t), ka, kb, round(v, 1)))
    P = [(k, mesh(k, q)) for k in base + add]; blk = []
    for key, want in screws:
        for kind, p, dd, mate in scr(key, want):
            if q: T = M.pose(IT[key][0], q); p = trimesh.transform_points([p], T)[0]; dd = T[:3, :3] @ dd
            r = 3.0 if kind.startswith("M2.5") else 2.0
            p0 = p - dd * 0.4; c = trimesh.creation.cylinder(radius=r, segment=[p0, p0 - dd * 60], sections=24)
            hits = [(k, round(v, 1)) for k, m in P for v in [vol(c, m)] if v > 0.5]
            ns.append((kind, mate, key, np.round(p, 2).tolist(), np.round(dd, 3).tolist()))
            if hits: blk.append((key, kind, mate, np.round(p, 1).tolist(), hits))
    return dict(name=name, add=add, path_bad=bad[:8], screws=ns, blocked=blk)


def build():
    # 귀는 같은 이름이 둘 — 두 번째를 ear#2 로
    ears = [i for i in M.load()["items"] if i[1] == "ear"]; IT["head/ear"], IT["head/ear#2"] = ears[0], ears[1]
    G, steps = {}, []
    for g, name, add, d, sc, q, fixed in seq():
        A = []
        for x in add: A += G.pop(x[1:]) if x[0] == "+" else [x]
        base = G.get(g, []); b, a = (list(fixed), [x for x in A if x not in fixed]) if fixed else (base, A)
        steps.append((name, b, a, d, sc, q)); G[g] = base + A
    return steps, G


if __name__ == "__main__":
    steps, G = build(); left = set(IT) - {k for v in G.values() for k in v}
    with ProcessPoolExecutor(32) as ex: R = list(ex.map(run, steps))
    tot = {}
    for r in R:
        for s in r["screws"]: tot[s[0]] = tot.get(s[0], 0) + 1
        print(f"{'통과' if not r['path_bad'] and not r['blocked'] else '막힘'} {r['name']}  나사 {len(r['screws'])}")
        for b in r["path_bad"][:4]: print("     길:", b)
        for b in r["blocked"][:6]: print("     드라이버:", b)
    allsc = sum(len(SCR.get(n, [])) for n, _, _ in M.placements())
    print("묶음 끝:", {k: len(v) for k, v in G.items()}, " 안 놓인 것:", left); print("걸음", len(R), " 나사", tot, "합", sum(tot.values()), " 목록 전체", allsc)
    json.dump(R, open("../out24/order_v24.json", "w"), ensure_ascii=False, indent=1)
