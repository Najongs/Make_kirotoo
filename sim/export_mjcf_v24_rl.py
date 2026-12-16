"""강화학습용 kitoru_v24_rl.xml: kitoru_v24.xml 과 몸체 · 관절 · 질량 · 보이는 메시는 같고, 충돌만 상자 몇 개로 바꾼다.
규칙은 v22 / v23 rl(sim/export_mjcf_rl.py)과 같다 — 무리(몸통 T · 머리 H · 팔 A · 고관절 롤 + 허벅지 U · 정강이 S · 발목 + 발 F)마다 비트 하나,
부모 자식은 빠짐, 같은 다리에서는 정강이 ↔ 발 · 허벅지 ↔ 발목 + 발만 닿음, 발 패드 구 5개는 바닥만. 상자 자리는 부품 메시의 높이별 크기에서 읽음(mm, 몸체 좌표, 오른쪽).
v23 과 다른 것: 반바지 고리 · 귀 축 · 크랭크 없음, 패드 구는 진짜 고무 패드 자리.
실행: code_v24 에서 python ../sim/export_mjcf_v24_rl.py (export_mjcf_v24.py 뒤에)"""
import os, sys, xml.etree.ElementTree as ET, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "code_v24"))
import model as M
SRC, DST = (os.path.join(HERE, "model", f) for f in ("kitoru_v24.xml", "kitoru_v24_rl.xml")); DT, PAD_R = 0.002, 5.0
LEG = {"hip_roll_link": {"roll_upper": ((-24.5, -17, -57), (24.5, 17, 11)), "roll_lower": ((-18.8, -17, -88.8), (18.8, 17, -57))},
       "thigh": {"thigh_top": ((-14, -24.5, -33), (14, 24.5, 10)), "thigh_mid": ((-17.5, -25.5, -62), (17.5, 25.5, -33)), "thigh_low": ((-18.8, -17, -106.3), (18.8, 17, -62))},
       "shank": {"shank_top": ((-14, -24.5, -33), (14, 24.5, 10)), "shank_mid": ((-17.5, -25.5, -62), (17.5, 25.5, -33)), "shank_low": ((-18.8, -17, -106.3), (18.8, 17, -62))},
       "ankle_link": {"ankle_low": ((-68, -24.5, -14), (13, 24.5, 14)), "ankle_mid": ((-68, -24.5, 14), (-10, 24.5, 19)), "ankle_back": ((-68, -18.8, 19), (-34, 18.8, 40.6))},
       "foot": {"foot_box": ((-75.5, -49, -28), (60, 21, -24)), "foot_front": ((-32, -13.5, -24), (-26.5, 13.5, 8)), "foot_rear": ((-75.5, -13.5, -24), (-70, 13.5, 8))},
       "arm": {"arm_box": ((-18.8, -35.6, -121.2), (18.8, 0, 8))},
       "forearm": {"forearm_top": ((-14, -24.5, -62), (14, 24.5, 0)), "hand": ((-14, -24.5, -110), (14, 17, -62))}}
G = ["T", "H", "RA", "LA", "RU", "RS", "RF", "LU", "LS", "LF"]; BIT = {g: 1 << (2 + i) for i, g in enumerate(G)}; LEGS = G[4:]
PART = {"T": ["H", "RA", "LA"] + LEGS, "H": ["T", "RA", "LA"] + LEGS, "RA": ["T", "H"] + LEGS, "LA": ["T", "H"] + LEGS}
for S, O in ("RL", "LR"):
    o = [O + "U", O + "S", O + "F", "T", "H", "RA", "LA"]
    PART[S + "U"], PART[S + "S"], PART[S + "F"] = o + [S + "F"], o + [S + "F"], o + [S + "S", S + "U"]
assert all(g in PART[q] for g, ps in PART.items() for q in ps)
grp = lambda b: {"torso": "T", "head": "H"}.get(b) or b[0] + ("A" if b.endswith("arm") else "U" if b.endswith(("hip_roll_link", "thigh")) else "S" if b.endswith("shank") else "F")
f3 = lambda v: " ".join("%.6g" % (x * 1e-3) for x in v)


def box(nm, lo, hi, c):
    lo, hi = np.array(lo, float), np.array(hi, float); return dict(name=nm, type="box", pos=f3((lo + hi) / 2), size=f3((hi - lo) / 2), **{"class": c})


def head_boxes():
    """머리 껍데기: |y| 폭마다 가장자리 가까이의 x · z 크기를 재서 겹친 상자 셋 + 귀 상자 둘."""
    o = np.array(M.JOINTS["head_nod"][3], float); it = [i for i in M.load()["items"] if i[0] == "head"]
    P = np.concatenate([trimesh.sample.sample_surface(i[3], 80000, seed=0)[0] for i in it if i[1] in ("head_shell", "face")]) - o; out = []
    for nm, Y in (("head_core", 60.0), ("head_mid", 80.0), ("head_wide", float(np.abs(P[:, 1]).max()))):
        q = P[(abs(P[:, 1]) > Y - 6) & (abs(P[:, 1]) <= Y)]; out.append((nm, (q[:, 0].min(), -Y, q[:, 2].min()), (q[:, 0].max(), Y, q[:, 2].max())))
    for i in it:
        if i[1] == "ear":
            b = i[3].bounds - o; out.append((f"ear_{'L' if b[0][1] > 0 else 'R'}_box", b[0], b[1]))
    return out


tree = ET.parse(SRC, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))); root = tree.getroot()
for body in root.iter("body"):
    b = body.get("name"); cols = [g for g in body.findall("geom") if g.get("class") in ("col", "col_leg", "pad")]
    pads = [g.get("pos") for g in cols if g.get("class") == "pad"]; new = []
    for g in cols: body.remove(g)
    if b == "torso": new = [box("torso_box", (-93, -75, 223.5), (70, 75, 324.8), "rl_T")]
    elif b == "head": new = [box(n, l, h, "rl_H") for n, l, h in head_boxes()]
    elif b[2:] in LEG:
        for n, (l, h) in LEG[b[2:]].items():
            l, h = list(l), list(h)
            if b[0] == "L": l[1], h[1] = -h[1], -l[1]
            new.append(box(f"{b[0]}_{n}", l, h, "rl_" + grp(b)))
    for k, p in enumerate(pads):
        x, y, z = map(float, p.split()); new.append(dict(name=f"{b}_pad{k}", type="sphere", size="%.6g" % (PAD_R * 1e-3), pos="%.6g %.6g %.6g" % (x, y, z - 0.003 + PAD_R * 1e-3), **{"class": "rl_pad"}))
    k = max([i for i, e in enumerate(list(body)) if e.tag in ("geom", "inertial")]) + 1
    for i, a in enumerate(new): body.insert(k + i, ET.Element("geom", a))
asset = root.find("asset")
for m in [m for m in asset.findall("mesh") if m.get("name").startswith("col_")]: asset.remove(m)
robot = next(d for d in root.find("default").iter("default") if d.get("class") == "robot")
RGB = dict(T="0.9 0.4 0.2 0.4", H="0.9 0.7 0.2 0.4", A="0.2 0.6 0.9 0.4", R="0.9 0.2 0.6 0.4", L="0.6 0.2 0.9 0.4")
for nm, ct, ca, rgba in [(f"rl_{g}", 1 | BIT[g], 2 | sum(BIT[q] for q in PART[g]), RGB["A" if g[1:] == "A" else g[0]]) for g in G] + [("rl_pad", 1, 2, "0.1 0.1 0.1 1")]:
    ET.SubElement(ET.SubElement(robot, "default", {"class": nm}), "geom", dict(group="3", contype=str(ct), conaffinity=str(ca), density="0", rgba=rgba))
con = root.find("contact"); root.remove(con); root.find("option").set("timestep", "%g" % DT); root.set("model", "kitoru_v24_rl")
root.insert(0, ET.Comment(" generated by sim/export_mjcf_v24_rl.py from kitoru_v24.xml: 충돌 = 상자(규칙은 그 파일 머리말), 시간 간격 0.002. Do not edit by hand. "))
ET.indent(tree, space="  "); tree.write(DST, encoding="unicode")

import mujoco
m = mujoco.MjModel.from_xml_path(DST); d = mujoco.MjData(m)
print(f"nbody {m.nbody} nu {m.nu} 충돌 {int(((m.geom_contype | m.geom_conaffinity) > 0).sum())} 시간 간격 {m.opt.timestep} 질량 {m.body_mass.sum():.4f}")
