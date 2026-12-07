"""v21 body = v21 head (build21_head: v20 geometry, nod -20 .. +28) + torso / head print fits opened up (first print
kit for the torso and the head, owner 2026-11-27).  Only torso / head printed parts change; legs and arms stay v20.

Fits (build20 rules: sliding / snap gaps >= 0.25 per side, fits per side >= 0.3 where a part drops over another)
  * snap hooks (build14.hook): every hook arm sat 0.15 from the face its barb hooks behind (head seam hooks, head
    bottom hook, face plate hooks -> catch bars, crest hooks -> top wall slots, lid hooks -> frame wall windows).
    The arm (with its barb) moves SNAP_EXTRA away from that face -> 0.25; the barb catch shrinks 0.85 -> 0.75 and
    the room behind the arm in the crest slots 1.0 -> 0.9 (still more than the 0.75 the barb has to deflect)
  * head seam tongue (back part, under the front part's top wall): 0.15 -> 0.25
  * shorts flange hole round the frame walls (y +-60.2 for the walls at +-60): 0.2 -> 0.3 per side (the 0.07 of
    sim/tests/fit_gaps_v20.py was the flange bottom resting on the pelvis plate top, a seat, not a gap)
  * cover dovetails (frame rail <-> cover channel): flank gap 0.18 / face gap 0.2 -> 0.3 (channel widened)
  * lid plug back edge at x -65 dropped into the frame flush with the back wall face (gap 0): -> -65 + LID_BACK_GAP
Nothing else is moved; parts are written to out20/print_parts/<name>.stp (torso / head only) by __main__.

Assembly durability (owner 2026-11-27 after the first prints: joints broke while assembling; assume a coarse print,
+-0.4 mm, 0.3 mm layers): no snaps, dovetail as a loose guide only, no small press fits, no printed pins < 3 mm
  * every snap hook arm bent across the layers (insertion axis = the part's print-up axis) with a square root:
    lid 4 -> M2.5 screws down into pads on the frame walls; face plate 2 -> M2.5 from the front into bosses on the
    head front; head seam sides 2 -> M2.5 through the front part's side wall into tabs of the back part (heads under
    the ear cups); head seam bottom 1 and crest 4 -> removed (seam held by 2 screws + top tongue, crest glued)
  * fits per side >= 0.4 (tongue, shorts flange, lid back edge, dovetail -> guide; the lid screws hold the covers)
  * inserts glued with 0.4 per side: eyes, mouth, ear discs, antennas (now printed lying on a flat), camera clip
    screwed (M2) instead of the 2 mm printed pins; shelf pins -> steel 3 mm dowels glued in the ledges; yoke pegs ->
    4 x M2.5 down into the lid; yoke uprights 20 -> 24 wide with a round top (wall round the 688 seat 2 -> 4)
  * nod crank redrawn on the XL430 horn (pad to the horn face, centre 9, 4 x M2 x 5 on PCD 16 at 0 / 90 / 180 /
    270 deg, counterbores 4.4); rods' pin holes 3.2 -> 3.4
  * hip yaw servos: + the case holes 3 / 4 (13 / 14) on the outer side wall (pad over the wall window)

Second pass (2026-11-27, coarse print: walls >= 2, features >= 3, gaps >= 0.4)
  * shell walls 1.2 -> SHELL_T 2.0, grown inward, outside unchanged (shell_walls): head back / front box shell, back
    plate, crest, ear cups (rim + lid), shirt covers (box shell + shoulder band); the 45 deg stepped rings (head back
    chamfer, face bevel) get BEV_T 2.83 radial = 2.0 normal; the face plate is 0.2 smaller per side so the two rim rings
    keep FACE_GAP 0.4 to it (was 0.2). Things on the old inner faces follow: seam tabs 0.8 inward, seam tongue 0.95 ->
    3.0 thick with 0.4 under the front top wall, 684 seats r 4.5 through the new side-wall layer, amp board 0.8 up,
    lid plug clipped to the new cover inside. Obsolete hook windows filled (ear hook slots, crest slots, seam bottom
    window); nod rod slot y 19.5 -> 19.4 (0.4 / 0.5 to the rod). Shorts stay 1.2 (they set the hip pitch limit).
  * shirt cover dovetail (no screws, owner): rail neck 7 at d 7 -> tip 11.5 at d 11.5 (depth 3 -> 4.5), pedestal 10
    wide with a 1 mm root chamfer, gap 0.5 per face, channel block 20 (+ 1 mm root chamfers) with side walls >= 3.4,
    3 mm stepped entry flare at the channel bottom; rails moved to x 15.5 / -23.5 (block clear of the shoulder slot and
    the cover seam); shorts flange notches c +- 5.3 -> +- 6.4
  * horizontal holes in print orientation -> teardrops pointing up (teardrops, last pass)

Fix (2026-11-28): the shorts flange hole corners (-86, +-60.4) sat outside the flange outline since build17, so the
STEP carried the hole as an extra solid (flange printed closed); the 2 corners -> chamfers SHORTS_RIM inside the
outline arcs (shorts_hole_corners)

Fix (2026-11-28, STEP solid audit print_tests/tools/step_audit.py): antenna loop -> arc + chord (its fillets overlapped,
solid inside out); lid plug U band split into its simple pieces (outline crossed itself at the back corners,
lid_plug_split); camera FFC slots in the head floor / lid cap 16 -> 20 wide, r 1 (camera_cable_slots)

Fix (2026-11-30, owner: needless gaps catch support; servo side screws too short): gaps found by
print_tests/tools/gap_scan.py filled (fill_gaps: frame lid hook windows, frame wall bottom corners, head_front bevel
stair over the catch bars, head_back nod servo pad front edge; seam tab edge + 0.1); hip yaw outer case screws
counterbored to a 4.6 stack for M2.5 x 8 (yaw_counterbores; the back rail wedge cut back over the upper x -28 head)

Fix (2026-12-01, owner: the screws on hand are 10 mm at most): lid screws M2.5 x 14 -> x 10. The lid boss d 7 -> a D shape
r LID_BOSS_R (round toward the torso centre, out to the plug band at |y| 60) with a counterbore d 6.2 (pan head 5.0 at
+-0.4) down to LID_SEAT_Z: stack 6.3 -> 2.5, 7.5 in the frame pad (pilot 10 deep). The plug band arms and the yoke rib
are cut round the boss (lid_boss_clear: their outlines held the counterbore without its centre, so it was not drilled
there). The x -32 / +y screw (pad and boss) moves to x LID_JACK_SITE_X: its pad overlapped the DC jack body (0.18 mm)
and the bigger boss needs 0.4 to it

Fix (2026-12-07, owner: the neck yoke bearing uprights break soon; one strand at the shaft height was about 4 x 5 mm across
the layers): uprights r 12 -> YOKE_R 16 round top with straight sides to the bed (seat wall 3.9 -> 7.9), base plate x
-12 .. 12 -> -16 .. 14.5 (lid exhaust slot from x 15), 45 deg buttresses on the outer faces beside the seat (yoke).
Upright thickness (y) 5 kept, pending the main's decision: the yoke screw heads (x +-8, y +-6, pan d 5) end at |y| 8.5,
so an inward bearing stop ledge (inner face >= 9.0) would be < 1 mm (move the screws or thicken outward instead)
"""
import os, sys, json, math
import numpy as np
import build, build4
import build21_head as BH
from build21_head import *          # noqa  (build20 names)
import build14 as B14

SNAP_EXTRA = 0.1            # (ear hooks only; build16 drops them)
TONGUE_GAP = 0.4
TONGUE_T = 3.0              # head seam tongue thickness (was 0.95)
SHORTS_GAP = 0.4            # shorts flange hole -> frame wall, per side
SHORTS_RIM = 3.0            # shorts flange hole back corners -> flange outline arc, least rim (shorts_hole_corners)
DOVE_GAP = 0.5              # cover channel -> frame rail, per face (a loose guide: the lid screws hold the covers)
SHELL_T = 2.0               # head / crest / ear cup / shirt cover walls (build6.T 1.2), grown inward, outside kept
BEV_T = SHELL_T * math.sqrt(2)   # radial width of the 45 deg stepped rings (head back chamfer, face bevel) -> normal 2.0
FACE_GAP = 0.4              # face plate outline -> face rim, per side (was 0.2): plate 0.2 smaller per side
# shirt cover dovetail (owner 2026-11-27: no extra screws, a bigger slide for a coarse print), d = |y| - 60
RAIL_X = {"front": 15.5, "back": -23.5}   # was 12 / -22: the 22 mm channel block clears the shoulder slot (x <= 4) and
                                           # the cover seam (x -11.75); the pedestal clears the wall windows (x 22, -31)
DV_NECK_D, DV_DEPTH, DV_NECK_HW, DV_SLOPE = 7.0, 4.5, 3.5, 0.5   # neck 7 wide at d 7, tip 11.5 wide at d 11.5
DV_BLOCK_HW = 10.0          # channel block half width (side wall 3.4 at the groove bottom)
DV_FLARE = ((280.0, 1.2), (281.0, 0.8), (282.0, 0.4))   # channel entry flare: 1 mm steps (z0, offset of the groove)
LID_BACK_GAP = 0.4          # lid plug back edge (x -65) -> frame back wall face / OpenCR channel
GAP = 0.4                   # coarse print: per side for inserts / sliding parts
TAP_R, CLR_R, CB_R = 1.1, 1.6, 2.9    # M2.5 tapping screw: printed pilot 2.2 (drill 2.2 after printing), clearance 3.2
                                      # (2.9 -> 3.2 owner 2026-12-01: low-res printer closed the M2.5 holes), head 5.8
M2_TAP_R, M2_CLR_R = 0.8, 1.2         # M2 (camera)
LID_BOSS_R = 5.5            # lid screw boss: counterbore r 3.1 + wall 2.4
LID_CB_R = 3.1              # lid screw counterbore d 6.2 (pan head 5.0, +-0.4 print)
LID_SEAT_Z = 332.5          # lid screw head seat: 2.5 over the frame pad top (z 330): M2.5 x 10 -> 7.5 in the pad
LID_JACK_SITE_X = -30.0     # the x -32 / +y lid screw: was 1.3 from the DC jack (centre (-39.5, 45), r 5.5) -> 0.98
LOG = {}
BODY_LINKS = ("torso", "head", "ears", "nod_crank", "nod_rod", "ear_rod")
# being printed by the owner (2026-11-27): geometry and STEP stay as v20; fits to them change on the receiving part only
FROZEN = ()                 # 2026-11-27: the parts already printed may change too
PART_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out20", "print_parts")


def _hook(ins, flex, root, catch, face, w0, w1, rgb, t=B14.HT_, b=B14.HB):
    """snap hooks -> screws / glue (module docstring). Arm length L = |catch - root| + 3b, thickness t, barb b:
    bending strain at the root eps = 1.5 t b / L^2 (cantilever), logged for the kit table"""
    sf = 1 if flex[0] == "+" else -1
    L = abs(catch - root) + 3 * b
    rec = dict(ins=ins, flex=flex, face=round(face, 2), arm_mm=round(L, 1), t_mm=t, barb_mm=round(b - SNAP_EXTRA, 2),
               strain_pct=round(150 * t * b / L ** 2, 2))
    LOG.setdefault("hooks", []).append(rec)
    if ins[1] == "y":                        # ear hooks: dropped later by build16 (ears turn on the axle)
        rec["now"] = "dropped by build16"
        return _HOOK0(ins, flex, root, catch, face - sf * SNAP_EXTRA, w0, w1, rgb, t=t, b=b)
    if ins == "+x" and flex[1] == "y":       # head seam side: tab of the back part under the front part's side wall
        s = sf
        y_out = s * (B14.HW - SHELL_T - GAP)
        y_in = s * (B14.HW - SHELL_T - GAP - 7.0)
        zc = (w0 + w1) / 2
        rec["now"] = "M2.5 x 10 through the front side wall"
        ya, yb = sorted((y_in, s * (B14.HW - SHELL_T + 0.1)))
        yc, yd = sorted((y_in, y_out))
        return [B14.box((-3, ya, zc - 4.5), (B14.XS, yb, zc + 4.5), rgb),
                B14.poly("z", zc - 4.5, zc + 4.5, [B14.W(x=-3, y=y_in), B14.W(x=-3, y=s * (B14.HW - SHELL_T + 0.1)),  # 45 deg
                                                   B14.W(x=-3 - abs(y_in - s * (B14.HW - SHELL_T + 0.1)),            # under
                                                         y=s * (B14.HW - SHELL_T + 0.1))], rgb),                    # the tab
                # tab edge SEAM_X + 3.6 (was 3.5, 2026-11-30): 2.04 past the teardrop point (full point, no 0.1 flat top)
                PROFI("y", yc, yd, rrect(zc - 4.5, zc + 4.5, B14.XS - 0.5, SEAM_X + 3.6, 0), [], rgb, [(zc, SEAM_X, TAP_R)])]
    rec["now"] = {"-z": "lid: M2.5 into the frame wall pads" if abs(abs(face) - 54.85) < 0.01 else "crest: glued",
                  "+x": "head seam bottom: removed", "-x": "face plate: M2.5 into head front bosses"}.get(ins, "?")
    return []


def _frame_rail(s, c):
    """build14.frame_rail made bigger (owner 2026-11-27): pedestal 10 wide d 0 .. DV_NECK_D with a 1 mm 45 deg root
    chamfer on the wall, dovetail neck 2 DV_NECK_HW at d DV_NECK_D -> tip at d + DV_DEPTH (flank slope DV_SLOPE),
    z 270 .. 316 (the rail top is the covers' stop), one 45 deg wedge under it down to the wall (prints +z)"""
    W, poly = B14.W, B14.poly
    y = lambda d: s * (60.0 + d)
    n0, n1 = DV_NECK_D, DV_NECK_D + DV_DEPTH
    w0, w1 = DV_NECK_HW, DV_NECK_HW + DV_SLOPE * DV_DEPTH
    return [poly("z", 270, 316, [W(x=c - 6, y=y(0)), W(x=c + 6, y=y(0)), W(x=c + 5, y=y(1)), W(x=c + 5, y=y(n0)),
                                 W(x=c - 5, y=y(n0)), W(x=c - 5, y=y(1))], PRINT),
            poly("z", 270, 316, [W(x=c - w0, y=y(n0)), W(x=c + w0, y=y(n0)), W(x=c + w1, y=y(n1)), W(x=c - w1, y=y(n1))],
                 PRINT),
            poly("x", c - 6, c + 6, [W(y=y(0), z=270), W(y=y(n1), z=270), W(y=y(0), z=270 - n1)], PRINT)]


def _cover_channel(s, c, rgb):
    """female dovetail block for _frame_rail with DOVE_GAP on every face; the cover wall inner face is at d 15 -
    SHELL_T = 13, the block runs 0.4 into it with a 1 mm 45 deg root chamfer. The bottom 3 mm is a stepped entry flare
    (DV_FLARE: groove flanks out by 1.2 / 0.8 / 0.4, bottom deeper by up to 0.8) so the cover finds the rail top;
    closed top 316 .. 318 sits on the rail top; 45 deg gussets under the side walls stay 0.4 clear of the rail"""
    W, poly, box = B14.W, B14.poly, B14.box
    g, hw = DOVE_GAP, DV_BLOCK_HW
    y = lambda d: s * (60.0 + d)
    a0, a1 = DV_NECK_D + g, DV_NECK_D + DV_DEPTH + g        # mouth face, groove bottom
    dw = 15.0 - SHELL_T                                      # cover wall inner face (d)
    dt = dw + 0.4
    k = 1.0 / math.sqrt(1.0 + DV_SLOPE ** 2)                 # flank normal (k, -DV_SLOPE k)
    fx = lambda d, e=0.0: DV_NECK_HW + (g + e) * k + (d - DV_NECK_D + (g + e) * DV_SLOPE * k) * DV_SLOPE

    def loop(e):
        b = a1 + min(e, dw - 0.2 - a1)
        return [W(x=c - hw, y=y(a0)), W(x=c - fx(a0, e), y=y(a0)), W(x=c - fx(b, e), y=y(b)), W(x=c + fx(b, e), y=y(b)),
                W(x=c + fx(a0, e), y=y(a0)), W(x=c + hw, y=y(a0)), W(x=c + hw, y=y(dw - 1)), W(x=c + hw + 1, y=y(dw)),
                W(x=c + hw + 1, y=y(dt)), W(x=c - hw - 1, y=y(dt)), W(x=c - hw - 1, y=y(dw)), W(x=c - hw, y=y(dw - 1))]
    zs = [z for z, _ in DV_FLARE] + [DV_FLARE[-1][0] + 1.0]
    out = [poly("z", z0, z1, loop(e), rgb) for (z0, e), z1 in zip(DV_FLARE, zs[1:])]
    out.append(poly("z", zs[-1], 316, loop(0.0), rgb))
    out.append(box((c - hw - 1, min(y(a0), y(dt)), 316), (c + hw + 1, max(y(a0), y(dt)), 318), rgb))
    rail_hw = DV_NECK_HW + DV_SLOPE * DV_DEPTH
    for x0, x1 in ((c - hw, c - rail_hw - 0.65), (c + rail_hw + 0.65, c + hw)):
        out.append(poly("x", x0, x1, [W(y=y(a0), z=280), W(y=y(dt), z=280), W(y=y(dt), z=280 - (dt - a0))], rgb))
    LOG.setdefault("dovetail", []).append(dict(
        side=s, x=c, rail=dict(neck_d=DV_NECK_D, tip_d=DV_NECK_D + DV_DEPTH, neck_w=2 * DV_NECK_HW, tip_w=2 * rail_hw,
                               pedestal_w=10.0, z=(270, 316)),
        channel=dict(mouth_d=round(a0, 2), bottom_d=round(a1, 2), w_at_mouth=round(2 * fx(a0), 2),
                     w_at_bottom=round(2 * fx(a1), 2), block_w=2 * hw, side_wall_min=round(hw - fx(a1), 2),
                     behind_bottom=round(dw - a1, 2), z=(280, 318), flare=[list(f) for f in DV_FLARE]), gap=g))
    return out


_HOOK0 = B14.hook
SEAM_X = 18.7                # head seam side screw: x of its axis (the old window x 17 .. 20.4)
from build6 import PROFI
from shapes import rrect, circle_loop, circle_cap
import build16 as B16, build19 as B19, build20 as B20, x430_holes as X


def tongue(links):
    """head seam tongue (back part x 5 .. XS + 6, y +-10, under the top wall): 0.95 -> TONGUE_T thick; the part under
    the front part's top wall (now SHELL_T thick, inner face ZH + HH - SHELL_T) gets its top TONGUE_GAP below it
    (was 0.15), the back half runs 0.3 into its own top wall"""
    hb = links["head"]["parts"]["head_back"]
    top = B14.ZH + B14.HH - SHELL_T
    n = 0
    for i, x in enumerate(hb):
        if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - (B14.TOP_IN - 1.35)) < 1e-6:
            a = x[1]
            hi = top + 0.3 if a[2] > B14.TOP_IN else top - TONGUE_GAP
            hb[i] = (x[0], (a[0], top - TONGUE_GAP - TONGUE_T, hi, a[3], a[4], a[5]), x[2]); n += 1
    assert n == 2, n
    return dict(solids=n, gap=(0.15, TONGUE_GAP), thick=(round(1.35 - TONGUE_GAP, 2), TONGUE_T))


def shorts_flange(links):
    """flange hole edges along the frame walls (|y| 60.2) -> 60 + SHORTS_GAP"""
    sh = links["torso"]["parts"]["shorts"]
    n = 0
    for i, x in enumerate(sh):
        if x[0] == "rprism" and x[1][0] == "z" and x[1][4]:
            a = x[1]
            inn = [[(p[0], math.copysign(60.0 + SHORTS_GAP, p[1]) if abs(abs(p[1]) - 60.2) < 1e-6 else p[1]) + tuple(p[2:])
                    for p in l] for l in a[4]]
            n += sum(abs(abs(p[1]) - 60.2) < 1e-6 for l in a[4] for p in l)
            sh[i] = (x[0], (a[0], a[1], a[2], a[3], inn, a[5]), x[2])
    return dict(points=n, gap=(0.2, SHORTS_GAP))


def lid_back(links):
    """lid plug (z 330 .. 336.3, the U outline of build17): outline points at x -65 -> -65 + LID_BACK_GAP"""
    lid = links["torso"]["parts"]["lid"]
    n = 0
    for i, x in enumerate(lid):
        if x[0] == "rprism" and x[1][0] == "z" and x[1][1] >= 329.9 and x[1][2] <= 336.4 and len(x[1][3]) >= 8:
            a = x[1]
            o = [(-65.0 + LID_BACK_GAP if abs(p[0] + 65.0) < 1e-6 else p[0],) + tuple(p[1:]) for p in a[3]]
            n += sum(abs(p[0] + 65.0) < 1e-6 for p in a[3])
            lid[i] = (x[0], (a[0], a[1], a[2], o, a[4], a[5]), x[2])
    return dict(points=n, gap=(0.0, LID_BACK_GAP))


# ---------------------------------------------------------------- assembly durability (2026-11-27)
def _set_holes(s, fn):
    a = s[1]
    return (s[0], (a[0], a[1], a[2], a[3], a[4], fn(list(a[5]))), s[2])


def _in_outline(s, u, v, r=0.0):
    from matplotlib.path import Path
    loop = np.asarray(build4.sampled(s)[1][3])[:, :2]
    t = np.linspace(0, 2 * math.pi, 16, endpoint=False)
    return bool(Path(loop).contains_points(np.c_[u + r * np.cos(t), v + r * np.sin(t)] if r else [[u, v]]).all())


def drill(ss, axis, u, v, r, cb=None):
    """hole r through every rprism of the part along `axis` whose outline holds (u, v); cb = (r_cb, w0, w1): the
    stretch w0..w1 along the axis gets r_cb (solids straddling w0 / w1 are split there)"""
    out, n = [], 0
    for s in ss:
        if s[0] != "rprism" or s[1][0] != axis or not _in_outline(s, u, v):
            out.append(s); continue
        a = s[1]; n += 1
        cuts = sorted({a[1], a[2]} | ({w for w in cb[1:] if a[1] < w < a[2]} if cb else set()))
        for b0, b1 in zip(cuts[:-1], cuts[1:]):
            rr = cb[0] if cb and cb[1] - 1e-6 <= b0 and b1 <= cb[2] + 1e-6 else r
            out.append(("rprism", (a[0], b0, b1, a[3], a[4], list(a[5]) + [(u, v, rr)]), s[2]))
    ss[:] = out
    return n


def lid_sites():
    """lid screw sites (x, y): build14 hook x, the x -32 / +y one at LID_JACK_SITE_X (DC jack)"""
    return [(LID_JACK_SITE_X if s > 0 and c == -32.0 else c, s * 52.3) for s in (1, -1) for c in B14.LID_HOOK_X]


def lid_screws(links):
    """4 lid hooks -> 4 x M2.5 x 10 down through the lid into pads on the inner face of the frame side walls (pad
    8 x 6.2 x 10 + 45 deg gusset, pilot at |y| 52.3: 2.2 / 1.6 + wall to the pad faces); the lid gets a D boss
    (r LID_BOSS_R toward the centre, square out to the plug band edge |y| 60) under its cap down to the pad top and
    a counterbore LID_CB_R from the cap top down to LID_SEAT_Z"""
    T_ = links["torso"]["parts"]
    fr, lid = T_["torso_frame"], T_["lid"]
    rec = []
    R = LID_BOSS_R
    for c, yc in lid_sites():
        s = 1 if yc > 0 else -1
        y0, y1 = sorted((s * 49.0, s * 55.2))
        fr.append(PROFI("z", 320.0, 330.0, rrect(c - 4, c + 4, y0, y1, 0), [], PRINT, [(c, yc, TAP_R)]))
        fr.append(B14.poly("x", c - 4, c + 4, [B14.W(y=s * 55.2, z=320), B14.W(y=s * 49.0, z=320),
                                               B14.W(y=s * 55.2, z=313.8)], PRINT))
        v0, v1 = sorted((yc - s * R, s * 60.0))
        rv = (R, R, 0, 0) if s > 0 else (0, 0, R, R)        # round corners on the centre side
        lid.append(PROFI("z", 330.0, 336.3, [(c - R, v0, rv[0]), (c + R, v0, rv[1]), (c + R, v1, rv[2]), (c - R, v1, rv[3])],
                         [], B14.WHITE))
        nl = drill(lid, "z", c, yc, CLR_R, cb=(LID_CB_R, LID_SEAT_Z, 338.3))
        rec.append(dict(x=c, y=yc, lid_solids=nl, boss_r=R, cb_d=2 * LID_CB_R, seat_z=LID_SEAT_Z,
                        stack=round(LID_SEAT_Z - 330.0, 2), m25x10_in_pad=round(10.0 - (LID_SEAT_Z - 330.0), 2),
                        pilot_depth=10.0, cb_wall=round(R - LID_CB_R, 2)))
    return rec


def lid_boss_clear(links):
    """lid plug band arms / yoke rib (z 330 .. 336.3) that reach into a lid screw boss box without holding its centre
    (so drill skipped them and they filled part of the counterbore) -> cut to the pieces outside the box (0.05 into it
    on the centre side and beside it); the boss covers the box but its two round corners. Runs after lid_plug_split."""
    from matplotlib.path import Path
    from shapes import area as _area
    lid = links["torso"]["parts"]["lid"]
    R, big = LID_BOSS_R, 500.0
    rec = []
    for c, yc in lid_sites():
        s = 1 if yc > 0 else -1
        y_in, y_out = yc - s * R, s * 60.0                 # boss box: x c +- R, y y_in .. y_out
        ya, yb = sorted((y_in, y_out))
        box = [(c - R, ya), (c + R, ya), (c + R, yb), (c - R, yb)]
        rect = lambda u0, u1, v0, v1: [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
        # centre side of the box (0.05 into it) / beyond the band edge (none there) / beside the box (0.05 into it)
        keep_out = [rect(-big, big, -big, ya + 0.05), rect(-big, big, yb, big)] if s > 0 else \
                   [rect(-big, big, yb - 0.05, big), rect(-big, big, -big, ya)]
        keep_out += [rect(-big, c - R + 0.05, ya, yb), rect(c + R - 0.05, big, ya, yb)]
        out = []
        for x in lid:
            a = x[1]
            if not (x[0] == "rprism" and a[0] == "z" and 330.0 - 1e-6 <= a[1] and a[2] <= 336.3 + 1e-6):
                out.append(x); continue
            P = [(p[0], p[1]) for p in a[3]]
            if _in_outline(x, c, yc) or not B16.sh_clip(P, box) or abs(_area(B16.sh_clip(P, box))) < 0.01:
                out.append(x); continue
            assert all(p[2] == 0 for p in a[3]) and not a[4], "lid boss clear: polygon without loops"
            pieces = [q for q in (B16.sh_clip(P, k) for k in keep_out) if len(q) >= 3 and abs(_area(q)) > 0.01]
            for q in pieces:
                hs = [h for h in a[5] if Path(q).contains_point(h[:2])]
                out.append(PROFI("z", a[1], a[2], [(u, v, 0) for u, v in B16.ccw(q)], [], x[2], hs))
            assert sum(Path(q).contains_point(h[:2]) for q in pieces for h in a[5]) == len(a[5]), "lid boss clear: hole lost"
            rec.append(dict(site=(c, yc), z=(a[1], a[2]), pieces=len(pieces),
                            area_cut_mm2=round(abs(_area(P)) - sum(abs(_area(q)) for q in pieces), 1)))
        lid[:] = out
    return rec


def face_screws(links):
    """face plate side hooks -> M2.5 x 10 from the front into x bosses (d 7) standing on the catch bars"""
    H = links["head"]["parts"]
    yb, zc = 70.5, B14.FZ
    for s in (1, -1):
        H["head_front"].append(PROFI("x", 40.0, B14.FX - GAP, circle_loop(s * yb, zc, 3.5), [], B14.SKY,
                                     [(s * yb, zc, TAP_R)]))
        H["head_front"].append(B14.poly("z", zc - 3.5, zc + 3.5, [B14.W(x=40.0, y=s * (yb - 3.5)), B14.W(x=40.0, y=s * 72.15),
                                                               B14.W(x=40.0 - (72.15 - yb + 3.5), y=s * 72.15)], B14.SKY))
        drill(H["face_plate"], "x", s * yb, zc, CLR_R)
    return dict(y=yb, z=zc, boss_d=7.0, pilot_depth=round(B14.FX - GAP - 40.0, 1))


def seam_screws(links):
    """head seam side windows (x 17 .. 20.4) in the front part -> clearance hole at the tab's pilot"""
    hf = links["head"]["parts"]["head_front"]
    n = 0
    for i, s in enumerate(hf):
        if s[0] == "rprism" and s[1][0] == "y" and s[1][4]:
            a = s[1]
            keep = [l for l in a[4] if not (abs(min(p[1] for p in l) - 17.0) < 0.05 and abs(max(p[1] for p in l) - 20.4) < 0.05)]
            if len(keep) < len(a[4]):
                zc = (min(p[0] for p in a[4][0]) + max(p[0] for p in a[4][0])) / 2
                hf[i] = (s[0], (a[0], a[1], a[2], a[3], keep, list(a[5]) + [(zc, SEAM_X, CLR_R)]), s[2]); n += 1
    return n


def inserts(links):
    """eyes / mouth / ear discs / antennas: GAP per side + glue; antennas get a flat (printed lying on it);
    camera: M2 x 8 through clip + board into d 5 standoffs (printed 2 mm pins removed)"""
    H, E, T_ = links["head"]["parts"], links["ears"]["parts"], links["torso"]["parts"]
    for nm, y in (("eye_L", B14.EYE_L), ("eye_R", -B14.EYE_L)):
        s0 = H[nm][0]; a = s0[1]
        H[nm][0] = (s0[0], (a[0], a[1], a[2], B14.eye_pill(y, -GAP), a[4], a[5]), s0[2])
    m = B14.SMILE
    s0 = H["mouth"][0]; a = s0[1]
    from shapes import annulus_sector
    H["mouth"][0] = (s0[0], (a[0], a[1], a[2], annulus_sector(0, m[0], m[1] + GAP, m[2] - GAP, m[3] + 1.0, m[4] - 1.0),
                             a[4], a[5]), s0[2])
    for side, s in (("L", 1), ("R", -1)):
        d = E[f"ear_disc_{side}"]
        c, ax, r, h = d[1][1]
        d[1] = ("cyl", (c, ax, r - GAP, h), d[1][2])
        c, ax, r, h = E[f"antenna_{side}"][0][1]
        rgb = E[f"antenna_{side}"][0][2]
        # round rod with a flat at x c - 3.2 (bed when printed lying): the arc from -t to +t through +x, closed by the
        # chord (was the r 4 square loop clipped to width 7.2 with its r 4 fillets kept: the fillets overlapped and
        # the STEP solid came out inside out, gmsh -2.63 cm3; fixed 2026-11-28)
        t = math.degrees(math.acos(-3.2 / r))
        loop = circle_cap(c[0], c[1], r, -t, t)
        E[f"antenna_{side}"] = [PROFI("z", c[2], c[2] + h, loop, [], rgb)]
        ear = E[f"ear_{side}"]
        for i, x in enumerate(ear):
            if x[0] == "rprism" and x[1][0] == "z":
                ear[i] = _set_holes(x, lambda hs: [(h[0], h[1], h[2] + GAP) if abs(h[2] - r) < 1e-6 else h for h in hs])
    fp = H["face_plate"]
    cams = [(y, z) for y, z in B14.CAM_HOLES]
    fp[:] = [x for x in fp if not (x[0] == "cyl" and abs(x[1][2] - 1.0) < 1e-6)]
    for i, x in enumerate(fp):
        if x[0] == "cyl" and abs(x[1][2] - 2.2) < 1e-6:
            c, ax, r, h = x[1]
            fp[i] = PROFI("x", c[0] - h, c[0], circle_loop(c[1], c[2], 2.5), [], x[2], [(c[1], c[2], M2_TAP_R)])
    clip = H["camera_clip"]
    clip[:] = [_set_holes(x, lambda hs: [(h[0], h[1], M2_CLR_R) for h in hs]) for x in clip]
    # shelf pins: steel 3 mm dowels (glued in the frame ledges), shelf holes 3.0 + 2 GAP
    T_["shelf_dowels_3mm"] = [(x[0], x[1], B20.STEEL if hasattr(B20, "STEEL") else B16.STEEL) for x in T_.pop("shelf_pins") if x[0] == "cyl" and abs(x[1][2] - 1.5) < 1e-6]
    sh = T_["electronics_shelf"]
    sh[:] = [_set_holes(x, lambda hs: [(h[0], h[1], 1.5 + GAP) if abs(h[2] - 1.5) < 1e-6 else h for h in hs]) for x in sh]
    return dict(camera_screws=len(cams))


YOKE_R = 16.0               # neck yoke upright: round top r about the shaft (head floor underside = a plane 16.5 from the
                            # nod axis at every nod angle -> 0.5 left); sides straight down to the bed at x +-YOKE_R
YOKE_FOOT_X = 14.5          # ... but the +x foot only to x 14.5: the first lid exhaust slot starts at x 15 (build16 new_lid)
YOKE_SEAT_CLR = 0.5         # outer buttresses stop this far from the 688 seat circle (r 8.1): the bearing goes in from outside
YOKE_BUTTRESS = {-1: -23.0, 1: 19.3}   # 45 deg buttress foot y on the -y / +y outer face: head cheeks at |y| >= 24 (-y),
                                       # nod rod at y >= 19.8 (+y), 0.5 and more left


def yoke(links):
    """uprights: round top r YOKE_R about the shaft (wall round the 688 seat 4 -> 7.9) with straight sides down to the
    bed (a tombstone, x -YOKE_R .. YOKE_FOOT_X at the bed: lid exhaust slot); the r 16 circle stays 0.5 under the head
    floor plane (16.5 from the nod axis at every nod angle), the bottom corners are below the axis (the floor never
    reaches them in -20 .. +28). Base plate x +-12 -> -YOKE_R .. YOKE_FOOT_X under the wider feet (thickness kept:
    M2.5 x 10 goes 8.3 into the lid). 45 deg buttresses on the outer faces beside the seat (|x| >= 8.1 + YOKE_SEAT_CLR, bearing still pushed in from outside): -y down to y YOKE_BUTTRESS[-1],
    +y (x > 0 only; the rod anchor block sits on the -x half) to y YOKE_BUTTRESS[1]. The rod anchor arm (x -19.25 ..
    -9.9) now overlaps the +y upright over x -16 .. -9.9 (was -12 .. -9.9). pegs -> 4 x M2.5 x 10 down through the yoke
    base into the lid"""
    T_ = links["torso"]["parts"]
    yk, lid = T_["neck_yoke"], T_["lid"]
    zt, zb = B14.ZT9, 338.3
    up = B16.hull([(max(u, zb), v) for u, v in B16.circ(zt, 0.0, YOKE_R)] + [(zb, -YOKE_R), (zb, YOKE_FOOT_X)])
    out, ups = [], []
    for x in yk:
        if x[0] == "cyl":
            continue
        if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - zb) < 1e-6:          # base under the 688 seats:
            a = x[1]                                                                 # top 341.3 -> 340.0 (the
            yb = max(abs(p[1]) for p in a[3])                                        # bearings reach down to 340.5)
            x = ("rprism", (a[0], a[1], 340.0, [(-YOKE_R, -yb, 0), (YOKE_FOOT_X, -yb, 0), (YOKE_FOOT_X, yb, 0), (-YOKE_R, yb, 0)],
                            a[4], a[5]), x[2])
        if x[0] == "rprism" and x[1][0] == "y" and x[1][5] and abs(x[1][5][0][0] - zt) < 1e-6:
            a = x[1]
            x = ("rprism", (a[0], a[1], a[2], [(u, v, 0) for u, v in up], a[4], a[5]), x[2])
            ups.append(x)
        out.append(x)
    assert len(ups) == 2, len(ups)
    rgb = ups[0][2]
    xs = 8.1 + YOKE_SEAT_CLR
    bt = []
    for x in ups:
        g = 1 if x[1][1] > 0 else -1
        yf = x[1][2] if g > 0 else x[1][1]                    # outer face
        h = abs(YOKE_BUTTRESS[g] - yf)
        tri = [(yf, zb, 0.0), (yf + g * h, zb, 0.0), (yf, zb + h, 0.0)]
        for x0, x1 in ((xs, YOKE_FOOT_X), (-YOKE_R, -xs)):
            if g > 0 and x1 < 0:
                continue
            out.append(PROFI("x", x0, x1, tri, [], rgb))
            bt.append(dict(y_face=yf, foot_y=YOKE_BUTTRESS[g], top_z=round(zb + h, 2), x=(round(x0, 2), round(x1, 2))))
    yk[:] = out
    for px, py in B14.YOKE_PEGS:
        drill(yk, "z", px, py, CLR_R)
        for i, x in enumerate(lid):
            if x[0] == "rprism" and x[1][0] == "z":
                lid[i] = _set_holes(x, lambda hs: [(h[0], h[1], TAP_R) if abs(h[0] - px) < 1e-6 and abs(h[1] - py) < 1e-6 else h for h in hs])
    return dict(screws=len(B14.YOKE_PEGS), ring_r=YOKE_R, seat_wall=round(YOKE_R - 8.1, 2),
                strand_mm2_at_axis=round((YOKE_R - 8.1) * (ups[0][1][2] - ups[0][1][1]), 1), buttresses=bt)


def nod_crank_xl(links):
    """crank on the XL430 horn: disc r 12.5 + pad down to the horn face (build20 HORN_FACE), centre hole r HUB_R +
    HUB_CLR, 4 x M2 x 5 on PCD 16 at 0 / 90 / 180 / 270 deg (HORN_HOLE_D), counterbores CB_D with 2.0 under the head
    (build20.xl_horn_fit rules); pin holes 3.0 + 0.2 (pins glued); the pin and ear arms as before"""
    nc = links["nod_crank"]["parts"]
    sx, sz = B14.NOD_S
    y_srv = -3.7                                   # nod servo centre plane (build17.fix_nod)
    yf = y_srv + B20.HORN_FACE                     # horn face 15.3
    ycb = yf + B20.UNDER_HEAD                      # counterbore floor
    y0, y1 = 17.2, 19.7
    P1, P2, _ = B16.ear_geometry()
    px = sx + B14.NOD_R
    ring = [(sz + 8.0 * math.sin(a), sx + 8.0 * math.cos(a)) for a in (0, math.pi / 2, math.pi, 3 * math.pi / 2)]
    hc = B20.HUB_R + B20.HUB_CLR
    hd = B19.HORN_HOLE_D / 2
    arm = B16.hull(B16.circ(sz, sx, 12.5) + B16.circ(sz, px, 4.5) + B16.circ(P1[1], P1[0], 4.5))
    loop = [(u, v, 0) for u, v in arm]
    disc = [(u, v, 0) for u, v in B16.circ(sz, sx, 12.5)]
    sol = [PROFI("y", yf, ycb, disc, [], PRINT, [(sz, sx, hc)] + [(u, v, hd) for u, v in ring]),
           PROFI("y", ycb, y1, loop, [], PRINT, [(sz, sx, hc)] + [(u, v, B20.CB_D / 2) for u, v in ring] +
                 [(sz, px, 1.5 + 0.1), (P1[1], P1[0], 1.5 + 0.1)])]
    nc["nod_crank"] = sol
    for ln, nm in (("nod_rod", "nod_rod"), ("ear_rod", "ear_rod")):
        ss = links[ln]["parts"][nm]
        ss[:] = [_set_holes(x, lambda hs: [(h[0], h[1], 1.7) if abs(h[2] - 1.6) < 1e-6 else h for h in hs]) for x in ss]
    return dict(horn_face_y=round(yf, 2), thick=round(y1 - yf, 2), centre_d=2 * hc, screw_d=2 * hd, cb_d=B20.CB_D,
                thread_mm=round(B20.HORN_SCREW - B20.UNDER_HEAD, 1))


def yaw_side_screws(links):
    """hip yaw servos: case holes at servo y -4 on the outer side wall (holes 3 / 4 right, 13 / 14 left) -> pad
    over the wall window + CASE_HOLE_D through"""
    fr = links["torso"]["parts"]["torso_frame"]
    frames = X.servo_frames(links)
    rec = []
    for sv, f in sorted(frames.items()):
        if "yaw_servo" not in sv:
            continue
        pts = []
        for hn in (3, 4, 13, 14):
            p, n = X.HOLES[hn - 1]
            pw, nw = X.to_world(f, p, n)
            if abs(abs(pw[1]) - YAW_FACE) < 0.6 and pw[1] * nw[1] > 0:     # on the outer face (toward |y| 60)
                pts.append((hn, pw))
        if not pts:
            continue
        s = 1 if pts[0][1][1] > 0 else -1
        xs = [p[0] for _, p in pts]; zs = [p[2] for _, p in pts]
        y0, y1 = sorted((s * 55.0, s * 60.0))
        # top max(zs) + 6.5 (was + 5.0, 2026-11-30): room for the teardrop point of the head counterbore (yaw_counterbores)
        fr.append(PROFI("y", y0, y1, rrect(min(zs) - 4.0, max(zs) + 6.5, min(xs) - 8.4, max(xs) + 6.4, 0), [], PRINT,
                        [(p[2], p[0], B19.CASE_HOLE_D / 2) for _, p in pts]))
        rec.append(dict(servo=sv, holes=[hn for hn, _ in pts], world=[[round(float(c), 2) for c in p] for _, p in pts]))
        if YAW_FACE < 54.0:
            # inset pad between the servo face (+ 0.75 gap, as the wall was) and the wall, 0.05 into the wall; it stands
            # on the pelvis plate (z 235) so it prints without support; all 4 outer side screws through it
            allp = [X.to_world(f, p, n)[0] for p, n in X.HOLES]
            allp = [pw for pw, (p, n) in zip(allp, X.HOLES) if abs(abs(pw[1]) - YAW_FACE) < 0.6 and pw[1] * X.to_world(f, p, n)[1][1] > 0]
            assert len(allp) == 4, allp
            p0, p1 = sorted((s * (YAW_FACE + 0.75), s * 55.05))
            z0, z1, x0, x1 = YAW_PAD
            assert z0 <= min(p[2] for p in allp) - 4 and z1 >= max(p[2] for p in allp) + 4
            assert x0 <= min(p[0] for p in allp) - 4 and x1 >= max(p[0] for p in allp) + 4
            fr.append(PROFI("y", p0, p1, rrect(z0, z1, x0, x1, 0), [], PRINT, [(p[2], p[0], B19.CASE_HOLE_D / 2) for p in allp]))
            rec[-1]["inset_pad_y"] = (round(p0, 2), round(p1, 2))
    return rec


# ---------------------------------------------------------------- servo case screw length (owner 2026-11-30)
# "the M2.5 screws into the servo sides seem too short": XL430 case holes 2.1 x about 3.9 deep (references/XL-430_new.stp);
# kit screws M2.5 x 8 tapping. stack = screw head seat -> case face; bite = 8 - stack must be 3.0 .. 3.8
YAW_STACK = 4.6             # hip yaw outer case screws: stack 5.75 (wall 5 + gap 0.75, bite 2.25) -> 4.6 (bite 3.4)
# hip half width (build20.HIP_HALF_MM, owner 2026-12-06: 36): the yaw servo outer face comes in from |y| 54.25 to
# half + 14.25; a pad fills face + 0.75 .. the side wall (55) and the screws become M2.5 x 10 with stack 6.6 (bite 3.4,
# head seat inside the wall as before: the counterbore split below stays the same)
YAW_FACE = B20.HIP_HALF_MM + 14.25
if YAW_FACE < 54.0:
    YAW_STACK = 6.6
YAW_PAD = (235.0, 266.0, -34.0, 10.0)        # inset pad outline (z0, z1, x0, x1): on the pelvis plate, servo side face
YAW_WIN1 = (245.0, 296.0, -41.0, -31.0, 3.0)    # side wall window 1 (z0, z1, x0, x1, r), build15.WALL_WINDOWS
YAW_WIN2_Z0 = 243.6         # side wall window 2 bottom 245 -> 243.6 (under the yaw pad, z 243 ..): clear of the counterbore


def _notched_window(sites_z, xc, r):
    """outer layer loop (z, x, r): side wall window 1 + the counterbores r at (z, xc) for z in sites_z opening into it
    (their rim to the window would be 0.1): from the window edge x x1 a 45 deg line up to the teardrop point, the circle
    round the far side, back to the edge 2 below the centre (the lowest one opens into the window bottom)"""
    from shapes import orient
    z0, z1, x0, x1, rw = YAW_WIN1
    tip = r * math.sqrt(2)
    out = [(z0, x0, rw), (z1, x0, rw), (z1, x1, rw)]
    th0 = math.degrees(math.acos(-2.0 / r))                        # circle point 2 below the centre, window side
    bottom = False
    for c in sorted(sites_z, reverse=True):
        assert c - 2.0 >= z0 - 1e-6 and c + tip - (xc - x1) <= z1 - rw, c
        out += [(c + tip - (xc - x1), x1, 0.0), (c + tip, xc, 0.0)]
        for t in np.linspace(45.0, 360.0 - th0, 16):
            out.append((c + r * math.cos(math.radians(t)), xc + r * math.sin(math.radians(t)), 0.0))
        bottom = abs(c - 2.0 - z0) < 1e-6                          # opens into the window bottom edge: no corner
        if not bottom:
            out.append((c - 2.0, x1, 0.0))
    if not bottom:
        out.append((z0, x1, rw))
    return orient([(round(u, 4), round(v, 4), rr) for u, v, rr in out], False)


def yaw_counterbores(links):
    """hip yaw outer case screws (holes 1-4 R / 11-14 L at x -28 / -4, z 247 / 259): counterbore CB_R from the outside
    to |y| = case face + YAW_STACK (58.85, 3.85 under the head): the wall / pad (|y| 55 .. 60) split there, the outer
    layer gets the counterbores (teardrops later). x -4 pair: in the pad over window 2 (window bottom -> YAW_WIN2_Z0, pad
    top + 1.5 in yaw_side_screws). x -28 pair: in the wall between windows 1 and 2, opening into window 1
    (_notched_window). The back rail's 45 deg wedge (x -29.5 .. -17.5, root z 258.5 on the wall face) stood in front of
    the upper x -28 screw head: over the counterbore (x -29.5 .. -25.1) its root is raised in 0.5 mm x-slabs to 0.4
    above the teardrop's 45 deg lines (rail pedestal and dovetail unchanged)"""
    fr = links["torso"]["parts"]["torso_frame"]
    frames = X.servo_frames(links)
    sites = []
    for sv, f in sorted(frames.items()):
        if "yaw_servo" not in sv:
            continue
        for hn, (p, n) in enumerate(X.HOLES, 1):
            pw, nw = X.to_world(f, p, n)
            if abs(abs(pw[1]) - YAW_FACE) < 0.6 and pw[1] * nw[1] > 0:
                sites.append(dict(servo=sv, hole=hn, s=1 if pw[1] > 0 else -1, z=round(float(pw[2]), 4),
                                  x=round(float(pw[0]), 4), face=round(abs(float(pw[1])), 4)))
    assert len(sites) == 8, sites
    out, rec = [], dict(stack=(5.75, YAW_STACK), cb_d=2 * CB_R, sites=sites, split=0, wedge_slabs=0)
    for x in fr:
        a = x[1]
        if not (x[0] == "rprism" and a[0] == "y" and sorted((abs(a[1]), abs(a[2]))) == [55.0, 60.0]):
            out.append(x); continue
        s = 1 if a[1] > 0 else -1
        mine = [q for q in sites if q["s"] == s]
        ym = s * (mine[0]["face"] + YAW_STACK)
        at = lambda h, q: abs(h[0] - q["z"]) < 1e-3 and abs(h[1] - q["x"]) < 1e-3
        hit = [q for q in mine if any(at(h, q) for h in a[5])]
        if not hit:
            out.append(x); continue
        wall = len(a[4]) > 0
        loops = [[(YAW_WIN2_Z0 if abs(p[0] - 245.0) < 1e-6 else p[0],) + tuple(p[1:]) for p in l]
                 if sorted({round(p[1], 3) for p in l}) == [-12.0, 2.0] else l for l in a[4]]
        inner = (s * 55.0, ym) if s > 0 else (ym, s * 55.0)
        outer = (ym, s * 60.0) if s > 0 else (s * 60.0, ym)
        out.append(("rprism", (a[0], inner[0], inner[1], a[3], loops, a[5]), x[2]))
        if wall:      # x -28 pair: counterbores open into window 1 in the outer layer
            assert all(abs(q["x"] + 28.0) < 1e-3 for q in hit), hit
            w1 = [i for i, l in enumerate(loops) if sorted({round(p[1], 3) for p in l}) == [YAW_WIN1[2], YAW_WIN1[3]]]
            assert len(w1) == 1
            lo = list(loops); lo[w1[0]] = _notched_window([q["z"] for q in hit], hit[0]["x"], CB_R)
            out.append(("rprism", (a[0], outer[0], outer[1], a[3], lo, [h for h in a[5] if not any(at(h, q) for q in hit)]), x[2]))
        else:         # x -4 pair: pad over window 2
            out.append(("rprism", (a[0], outer[0], outer[1], a[3], a[4],
                                   [(h[0], h[1], CB_R) if any(at(h, q) for q in hit) else h for h in a[5]]), x[2]))
        rec["split"] += 1
    fr[:] = out
    assert rec["split"] == 4, rec["split"]
    # back rail wedge over the upper x -28 counterbore (_frame_rail: x c +- 6, (y, z) (60, 258.5) (71.5, 270) (60, 270))
    tip = CB_R * math.sqrt(2)
    out = []
    for x in fr:
        a = x[1]
        if not (x[0] == "rprism" and a[0] == "x" and abs(a[1] - (RAIL_X["back"] - 6)) < 1e-6 and len(a[3]) == 3
                and abs(min(p[1] for p in a[3]) - 258.5) < 1e-6):
            out.append(x); continue
        s = 1 if a[3][0][0] > 0 else -1
        q = [q for q in sites if q["s"] == s and abs(q["x"] + 28.0) < 1e-3 and q["z"] + tip + 0.4 > 258.5]
        assert len(q) == 1, q
        c, xc = q[0]["z"], q[0]["x"]
        xe = xc + CB_R                                       # -25.1: circle edge, the full wedge from here on
        out.append(("rprism", (a[0], xe, a[2], a[3], a[4], a[5]), x[2]))
        xs = np.linspace(a[1], xe, 10)
        for xa, xb in zip(xs[:-1], xs[1:]):
            dx = 0.0 if xa <= xc <= xb else min(abs(xa - xc), abs(xb - xc))
            zr = c + tip - dx + 0.4
            y0, yt = s * 60.0, s * (60.0 + 270.0 - zr)
            out.append(PROFI("x", xa, xb, [(y0, zr, 0), (yt, 270.0, 0), (y0, 270.0, 0)], [], x[2]))
            rec["wedge_slabs"] += 1
    fr[:] = out
    assert rec["wedge_slabs"] == 18, rec["wedge_slabs"]
    return rec


# ---------------------------------------------------------------- shell walls 1.2 -> 2.0 (2026-11-27, second pass)
QUAD = ((1, 1, 0, 90), (-1, 1, 90, 180), (-1, -1, 180, 270), (1, -1, 270, 360))      # build6.box_shell corners


def _thicken_shell(ss, axis, cu, cv, A, B, R, t1=SHELL_T, t0=B14.T, layer_holes=None):
    """build6.box_shell walls t0 -> t1 grown inward (outer surface kept): corner arcs r_in R - t0 -> R - t1, flat
    panels get their inner face moved by t1 - t0 (outline, cut-outs, holes kept). layer_holes(panel) may return
    holes for the added layer; then the panel stays and the layer is a separate solid with those holes"""
    from shapes import annulus_sector
    iu, iv = build.UVI[axis]
    nu, nv = "xyz"[iu], "xyz"[iv]
    corners = []
    for fu, fv, s0, s1 in QUAD:
        c = (cu + fu * (A - R), cv + fv * (B - R))
        corners.append((np.asarray(annulus_sector(*c, R - t0, R, s0, s1)), annulus_sector(*c, R - t1, R, s0, s1)))
    spans = [(nu, cu + A - t0, cu + A, cu + A - t1, cu + A), (nu, cu - A, cu - A + t0, cu - A, cu - A + t1),
             (nv, cv + B - t0, cv + B, cv + B - t1, cv + B), (nv, cv - B, cv - B + t0, cv - B, cv - B + t1)]
    out, nc, npn = [], 0, 0
    for s in ss:
        if s[0] == "rprism":
            a = s[1]
            if a[0] == axis and not a[4]:
                hit = [new if np.allclose(old, np.asarray(a[3])) else new[::-1] for old, new in corners
                       if len(old) == len(a[3]) and (np.allclose(old, np.asarray(a[3])) or np.allclose(old[::-1], np.asarray(a[3])))]
                if hit:
                    out.append(("rprism", (a[0], a[1], a[2], hit[0], a[4], a[5]), s[2])); nc += 1
                    continue
            hit = [sp for sp in spans if a[0] == sp[0] and abs(a[1] - sp[1]) < 1e-6 and abs(a[2] - sp[2]) < 1e-6]
            if hit:
                n_, o0, o1, b0, b1 = hit[0]
                npn += 1
                lh = layer_holes(s) if layer_holes else None
                if lh is None:
                    out.append(("rprism", (a[0], b0, b1, a[3], a[4], a[5]), s[2]))
                else:
                    l0, l1 = (b0, o0) if abs(b0 - o0) > 1e-9 else (o1, b1)
                    out += [s, ("rprism", (a[0], l0, l1, a[3], a[4], lh), s[2])]
                continue
        out.append(s)
    ss[:] = out
    return nc, npn


def _thicken_rings(ss, axis, x0, x1, t_of):
    """build6.ring steps (rounded-rect rings along axis between x0 .. x1): inner loop offset T -> t_of(a0, a1, half_u,
    half_v); the outside (the 45 deg stepped chamfer / bevel) is kept"""
    from shapes import orient
    n = 0
    for i, s in enumerate(ss):
        if s[0] != "rprism" or s[1][0] != axis or len(s[1][4]) != 1 or not (x0 - 1e-6 <= s[1][1] and s[1][2] <= x1 + 1e-6):
            continue
        a = s[1]
        us, vs = [p[0] for p in a[3]], [p[1] for p in a[3]]
        if len(a[3]) != 4 or abs(min(p[0] for p in a[4][0]) - min(us) - B14.T) > 1e-6:
            continue
        t = t_of(a[1], a[2], (max(us) - min(us)) / 2, (max(vs) - min(vs)) / 2)
        inner = rrect(min(us) + t, max(us) - t, min(vs) + t, max(vs) - t, max(a[3][0][2] - t, 0.5))
        ss[i] = ("rprism", (a[0], a[1], a[2], a[3], [orient(inner, False)], a[5]), s[2]); n += 1
    return n


def shell_walls(links):
    """head (back / front), crest, ear cups and shirt covers: shell walls T 1.2 -> SHELL_T 2.0, inward. Stepped 45 deg
    rings get BEV_T radial (2.0 normal), the two rings round the face plate keep FACE_GAP to it (plate 0.2 smaller);
    obsolete hook windows in the walls are filled (ear hook slots, crest slots, seam bottom window); what sat on an
    inner face moves with it (684 seats get their r 4.5 through the new layer, amp board 0.8 up)"""
    H, E, T_ = links["head"]["parts"], links["ears"]["parts"], links["torso"]["parts"]
    hb, hf = H["head_back"], H["head_front"]
    HW, HH, HR, ZH, HD = B14.HW, B14.HH, B14.HR, B14.ZH, B14.HD
    rec = {}
    ex, ez = B16.EAR_C

    def seat(s):        # head_back side walls: ear axle hole r 2.5 -> 684 seat r 4.5 through the added layer
        hs = s[1][5]
        return [(h[0], h[1], 4.5) if abs(h[0] - ez) < 1e-6 and abs(h[1] - ex) < 1e-6 else h for h in hs] \
            if any(abs(h[0] - ez) < 1e-6 and abs(h[1] - ex) < 1e-6 for h in hs) else None
    rec["head_back"] = _thicken_shell(hb, "x", 0.0, ZH, HW, HH, HR, layer_holes=seat)
    rec["head_front"] = _thicken_shell(hf, "x", 0.0, ZH, HW, HH, HR)
    assert rec["head_back"] == (4, 4) and rec["head_front"] == (4, 4), rec
    # back plate inside the chamfer
    n = 0
    for i, s in enumerate(hb):
        if s[0] == "rprism" and s[1][0] == "x" and abs(s[1][1] + HD) < 1e-6 and abs(s[1][2] - (-HD + B14.T)) < 1e-6:
            a = s[1]; hb[i] = ("rprism", (a[0], a[1], -HD + SHELL_T, a[3], a[4], a[5]), s[2]); n += 1
    assert n == 1
    # face plate 0.2 smaller per side, rim rings keep FACE_GAP to it
    fp = H["face_plate"]
    a = fp[0][1]
    fa, fb, fr = B14.FA - 0.2, B14.FB - 0.2, B14.FR - 0.2
    fp[0] = PROFI("x", a[1], a[2], rrect(-fa, fa, B14.FZ - fb, B14.FZ + fb, fr), a[4], fp[0][2], a[5])

    def t_front(x0, x1, hu, hv):
        if x1 <= B14.FX + 1e-6:
            return BEV_T
        return max(B14.T, min(BEV_T, hu - fa - FACE_GAP, hv - fb - FACE_GAP))
    rec["rings_back"] = _thicken_rings(hb, "x", -HD, -HD + B14.CH, lambda *a: BEV_T)
    rec["rings_front"] = _thicken_rings(hf, "x", B14.XB, HD, t_front)
    assert rec["rings_back"] == B14.CH and rec["rings_front"] == B14.BEV, rec
    # obsolete windows: ear hook slots (back side walls), crest hook slots (top walls), seam bottom window (front floor);
    # nod rod slot in the back floor y 19.5 -> 19.4 (rod y 19.8 .. 22.8: 0.4 / 0.5 per side)
    filled = 0
    top_z, bot_z = ZH + HH - SHELL_T, ZH - HH + SHELL_T
    for part, ss in (("head_back", hb), ("head_front", hf)):
        for i, s in enumerate(ss):
            if s[0] != "rprism" or not s[1][4]:
                continue
            a = s[1]
            side = a[0] == "y" and min(abs(a[1]), abs(a[2])) >= HW - SHELL_T - 1e-6 and part == "head_back"
            top = a[0] == "z" and abs(a[1] - top_z) < 1e-6
            floor = a[0] == "z" and abs(a[2] - bot_z) < 1e-6 and part == "head_front"
            if side or top or floor:
                filled += len(a[4])
                ss[i] = ("rprism", (a[0], a[1], a[2], a[3], [], a[5]), s[2])
            elif a[0] == "z" and abs(a[2] - bot_z) < 1e-6:
                ss[i] = ("rprism", (a[0], a[1], a[2], a[3], [[(p[0], 19.4 if abs(p[1] - 19.5) < 1e-6 else p[1], p[2])
                                                                for p in l] for l in a[4]], a[5]), s[2])
    rec["windows_filled"] = filled
    H["amp_MAX98357A"] = [B16.translate(x, (0, 0, SHELL_T - B14.T)) for x in H["amp_MAX98357A"]]
    # crest (glued on the head top)
    cr = H["crest"]
    cu, A_ = (B14.XB - 45.0) / 2, (B14.XB + 45.0) / 2
    rec["crest"] = _thicken_shell(cr, "z", cu, 0.0, A_, 27.0, 15.0)
    for i, s in enumerate(cr):
        if s[0] == "rprism" and s[1][0] == "z" and abs(s[1][1] - (B14.CZ1 - B14.T)) < 1e-6:
            a = s[1]; cr[i] = ("rprism", (a[0], B14.CZ1 - SHELL_T, a[2], a[3], a[4], a[5]), s[2])
    # ear cups: rim r 28.8 .. 30 -> 28 .. 30, lid 1.2 -> 2.0 (inward)
    from shapes import annulus_sector
    old = np.asarray(annulus_sector(ez, 0, 30 - B14.T, 30, 8, 352))
    for side, sg in (("L", 1), ("R", -1)):
        ear, n = E[f"ear_{side}"], 0
        for i, s in enumerate(ear):
            a = s[1]
            if s[0] != "rprism" or a[0] != "y":
                continue
            if len(a[3]) == len(old) and np.allclose(old, np.asarray(a[3])):
                ear[i] = ("rprism", (a[0], a[1], a[2], annulus_sector(ez, 0, 30 - SHELL_T, 30, 8, 352), a[4], a[5]), s[2])
                n += 1
            elif abs(a[2] - a[1] - B14.T) < 1e-6 and abs(max(abs(a[1]), abs(a[2])) - (HW + B14.EAR_T + 0.5)) < 1e-6:
                lo, hi = (a[2] - SHELL_T, a[2]) if sg > 0 else (a[1], a[1] + SHELL_T)
                ear[i] = ("rprism", (a[0], lo, hi, a[3], a[4], a[5]), s[2]); n += 1
        assert n == 2, (side, n)
    # shirt covers: box shell + shoulder band, lid plug clipped to the new inside at the top
    for half in ("front", "back"):
        rec[f"torso_cover_{half}"] = _thicken_shell(T_[f"torso_cover_{half}"], "z", B16.CU, 0.0, B16.CA, B16.CY, B16.CR_)
        assert rec[f"torso_cover_{half}"] == (2, 3), rec
    saved, B16.T = B16.T, SHELL_T
    try:
        bands = dict(zip(("front", "back"), B16.shoulder_lofts()))
        do, di = B16.top_inset()
    finally:
        B16.T = saved
    for half, band in bands.items():
        cv = T_[f"torso_cover_{half}"]
        k = [i for i, s in enumerate(cv) if s[0] == "loft"]
        assert len(k) == 1
        cv[k[0]] = band
    clip = B16.ccw(B16.cover_outline(di + 0.5))
    lid, n = T_["lid"], 0
    for i, x in enumerate(lid):
        if x[0] == "rprism" and x[1][0] == "z" and x[1][1] >= 329.9 and x[1][2] <= 336.4 and len(x[1][3]) >= 8:
            a = x[1]
            poly = B16.sh_clip([(p[0], p[1]) for p in a[3]], clip)
            lid[i] = PROFI("z", a[1], a[2], [(u, v, 0) for u, v in poly], a[4], x[2], a[5]); n += 1
    rec["lid_plug_clip"] = dict(solids=n, cover_inner_inset_at_top=round(di, 2))
    rec["t"] = (B14.T, SHELL_T, round(BEV_T, 2))
    return rec


def shorts_notches(links):
    """shorts flange notches over the rails (the shorts drop in from above before the covers): x c +- 5.3 ->
    c +- (rail root 6 + SHORTS_GAP); depth |y| 72.2 stays (rail tip d 11.5 -> 0.7 clear)"""
    sh = links["torso"]["parts"]["shorts"]
    hw, n = 6.0 + SHORTS_GAP, 0

    def fx(p):
        for c in RAIL_X.values():
            if abs(abs(p[0] - c) - 5.3) < 1e-6:
                return c + math.copysign(hw, p[0] - c)
        return p[0]
    for i, x in enumerate(sh):
        if x[0] == "rprism" and x[1][0] == "z" and x[1][4]:
            a = x[1]
            inn = [[(fx(p), p[1]) + tuple(p[2:]) for p in l] for l in a[4]]
            n += sum(fx(p) != p[0] for l in a[4] for p in l)
            sh[i] = (x[0], (a[0], a[1], a[2], a[3], inn, a[5]), x[2])
    assert n == 16, n
    return dict(points=n, notch_half_w=(5.3, hw))


def shorts_hole_corners(links):
    """shorts flange hole back corners: build17 moved the hole's back edge x -72 -> -86 (OpenCR USB plug from below),
    which put the corners (-86, +-60.4) outside the flange outline's R 49.4 back corner arcs (89.6 mm2 of hole outside
    the outline). The hole loop then crossed the outline and OCC read it as a separate solid added to the plate: every
    shorts STEP since out18 printed with the flange hole closed. Each hole point outside the outline -> a chamfer
    between the two points where its edges cross the arc offset SHORTS_RIM inward (the hole keeps x -86 at the USB
    plug, y -2 .. 6)"""
    sh = links["torso"]["parts"]["shorts"]
    n, cut = 0, []
    for i, x in enumerate(sh):
        if not (x[0] == "rprism" and x[1][0] == "z" and x[1][4]):
            continue
        a = x[1]
        mu = sum(p[0] for p in a[3]) / len(a[3])
        mv = sum(p[1] for p in a[3]) / len(a[3])
        arcs = [(c[0] + c[2] * math.copysign(1, mu - c[0]), c[1] + c[2] * math.copysign(1, mv - c[1]), c[2])
                for c in a[3] if c[2] > SHORTS_RIM]

        def outside(p):
            for cu, cv, R in arcs:
                # p lies in this corner's quadrant (beyond the arc centre towards the corner) and outside the arc
                if (p[0] - cu) * (cu - mu) > 0 and (p[1] - cv) * (cv - mv) > 0 and math.hypot(p[0] - cu, p[1] - cv) > R:
                    return cu, cv, R
            return None

        def cross(p, q, arc):
            """first point of the segment p -> q (p outside the outline) on the arc offset SHORTS_RIM inward"""
            cu, cv, R = arc
            R -= SHORTS_RIM
            du, dv = q[0] - p[0], q[1] - p[1]
            fu, fv = p[0] - cu, p[1] - cv
            A, B, C = du * du + dv * dv, 2 * (fu * du + fv * dv), fu * fu + fv * fv - R * R
            t = (-B - math.sqrt(B * B - 4 * A * C)) / (2 * A)
            r = (p[0] + t * du, p[1] + t * dv)
            assert 0 < t < 1 and (r[0] - cu) * (cu - mu) >= 0 and (r[1] - cv) * (cv - mv) >= 0, (p, q, t)
            return (round(r[0], 3), round(r[1], 3), 0)
        inn = []
        for l in a[4]:
            nl = []
            for j, p in enumerate(l):
                arc = outside(p)
                if arc is None:
                    nl.append(p)
                    continue
                assert p[2] == 0
                nl += [cross(p, l[j - 1], arc), cross(p, l[(j + 1) % len(l)], arc)]
                cut.append((p[:2], nl[-2][:2], nl[-1][:2]))
                n += 1
            inn.append(nl)
        sh[i] = (x[0], (a[0], a[1], a[2], a[3], inn, a[5]), x[2])
    assert n == 2, n
    return dict(corners=n, rim=SHORTS_RIM, chamfers=cut)


CAM_SLOT_HALF_W = 10.0      # camera FFC (16 wide) + servo cable slots, head floor and lid cap: y half width (was 8)
CAM_SLOT_R = 1.0            # their corner radius (was 3: the flat width was 10, the FFC is 16)


def camera_cable_slots(links):
    """head floor slot (build16 rrect(-58, -46, -8, 8, 3), head_back z 365-367) and lid cap slot (build16 CABLE
    (-58, -44, -8, 8) r 3, z 336.3-338.3): 16 wide like the camera FFC (15 pin, 1 mm pitch, 16 mm) with r 3 corners
    (flat 10), a printed -0.4 slot does not pass it -> y +-CAM_SLOT_HALF_W, corners CAM_SLOT_R (flat 18; x lengths 12 /
    14 kept: the nod servo plug EHR-3 about 8 x 5 passes first, then plug wire + FFC side by side)"""
    from shapes import rrect
    rec = []
    for ln, pn, x0, x1, z0 in (("head", "head_back", -58.0, -46.0, 365.0), ("torso", "lid", -58.0, -44.0, 336.3)):
        ss, n = links[ln]["parts"][pn], 0
        for i, x in enumerate(ss):
            if not (x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - z0) < 0.05):
                continue
            a = x[1]
            inn = []
            for l in a[4]:
                us, vs = sorted({round(p[0], 6) for p in l}), sorted({round(p[1], 6) for p in l})
                if len(l) == 4 and us == [x0, x1] and vs == [-8.0, 8.0]:
                    inn.append(orient(rrect(x0, x1, -CAM_SLOT_HALF_W, CAM_SLOT_HALF_W, CAM_SLOT_R), False)); n += 1
                else:
                    inn.append(l)
            ss[i] = (x[0], (a[0], a[1], a[2], a[3], inn, a[5]), x[2])
        assert n == 1, (pn, n)
        rec.append(dict(part=pn, x=(x0, x1), y=(-8.0, 8.0, -CAM_SLOT_HALF_W, CAM_SLOT_HALF_W), r=(3.0, CAM_SLOT_R)))
    return rec


def _split_loop(P):
    """polygon [(u, v)] crossing itself -> simple loops, split at each proper crossing"""
    n = len(P)
    for i in range(n):
        a, b = P[i], P[(i + 1) % n]
        for j in range(i + 2, n):
            if (j + 1) % n == i:
                continue
            c, d = P[j], P[(j + 1) % n]
            den = (b[0] - a[0]) * (d[1] - c[1]) - (b[1] - a[1]) * (d[0] - c[0])
            if abs(den) < 1e-12:
                continue
            t = ((c[0] - a[0]) * (d[1] - c[1]) - (c[1] - a[1]) * (d[0] - c[0])) / den
            u = ((c[0] - a[0]) * (b[1] - a[1]) - (c[1] - a[1]) * (b[0] - a[0])) / den
            if 1e-9 < t < 1 - 1e-9 and 1e-9 < u < 1 - 1e-9:
                X = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                return _split_loop(P[:i + 1] + [X] + P[j + 1:]) + _split_loop([X] + P[i + 1:j + 1])
    return [P]


def lid_plug_split(links):
    """lid plug U band (build17 plugU, clipped): its inner back corners (-58, +-53) lie beyond the outer back chamfers
    (-45, +-60) -> (-65, +-40), so the band's two arms and its back bar meet only at points and the outline crossed
    itself (STEP read with 4 open edges, 2026-11-28). The loop -> its simple pieces: the 2 arms and the back bar keep
    their outlines (no material added or moved), the 2 inside-out triangles beyond the chamfers are dropped. The
    pieces still hang from the lid cap (z 336.3 up) as before."""
    from shapes import area
    lid = links["torso"]["parts"]["lid"]
    out, rec = [], []
    for x in lid:
        if not (x[0] == "rprism" and x[1][0] == "z" and x[1][1] >= 329.9 and x[1][2] <= 336.4 and len(x[1][3]) >= 8):
            out.append(x); continue
        a = x[1]
        assert all(p[2] == 0 for p in a[3]) and not a[4] and not a[5], "lid plug: polygon without loops / holes"
        pieces = _split_loop([(p[0], p[1]) for p in a[3]])
        A = [area(q) for q in pieces]
        sg = math.copysign(1, max(A, key=abs))
        keep = [q for q, ar in zip(pieces, A) if ar * sg > 0.01]
        out += [PROFI("z", a[1], a[2], [(u, v, 0) for u, v in q], [], x[2]) for q in keep]
        rec.append(dict(z=(a[1], a[2]), pieces=len(pieces), kept=len(keep), kept_area_mm2=round(sum(abs(area(q)) for q in keep), 1),
                        dropped_area_mm2=round(sum(abs(ar) for ar in A if ar * sg <= 0.01), 1)))
    assert len(rec) == 2 and all(r["kept"] == 3 for r in rec), rec
    lid[:] = out
    return rec


def _seg_dist(P, Q):
    """min distance from the points P (n, 2) to the closed polyline Q (m, 2)"""
    A, B = Q, np.roll(Q, -1, axis=0)
    d = B - A
    t = np.clip(((P[:, None, :] - A[None]) * d[None]).sum(-1) / np.maximum((d * d).sum(-1), 1e-12)[None], 0, 1)
    return float(np.linalg.norm(P[:, None, :] - (A[None] + t[..., None] * d[None]), axis=-1).min())


def _loop_gap(P, Q):
    return min(_seg_dist(P, Q), _seg_dist(Q, P))


def teardrops(links, names):
    """holes whose axis lies across the part's print-up axis -> teardrop loops with the 45 deg point up (coarse print:
    no sagging roof). The point must leave min(SHELL_T, wall of the round hole) to the outline, to the cut-outs and to
    the other holes; if the full point does not, it is cut flat at the highest level that does (flat top >= r + 0.3
    above the centre, a short bridge); otherwise the hole stays round. Runs last (earlier passes find holes by radius)."""
    from matplotlib.path import Path
    from shapes import orient
    table = {r["part"]: r for r in json.load(open(os.path.join(PART_DIR, "parts.json")))}
    rec = {}
    for ln, L in links.items():
        for pn, ss in L["parts"].items():
            if pn not in names:
                continue
            up = UP.get(pn, (table[pn]["up"],))[0]
            k, sg = "xyz".index(up[1]), (1 if up[0] == "+" else -1)
            n = flat = kept = 0
            walls = []
            for i, s in enumerate(ss):
                if s[0] != "rprism" or s[1][0] == up[1] or not s[1][5]:
                    continue
                a = s[1]
                iu, iv = build.UVI[a[0]]
                tip = np.array((sg, 0.0) if iu == k else (0.0, sg))
                sp = build4.sampled(s)
                outer = np.asarray(sp[1][3])[:, :2]
                inn = [np.asarray(l)[:, :2] for l in (sp[1][5] if sp[0] == "prismh" else [])]
                holes, loops = [], list(a[4])
                for j, h in enumerate(a[5]):
                    c, r = np.array(h[:2]), h[2]
                    ring = np.c_[c[0] + r * np.cos(np.linspace(0, 2 * np.pi, 48, endpoint=False)),
                                 c[1] + r * np.sin(np.linspace(0, 2 * np.pi, 48, endpoint=False))]
                    others = [o for jj, o in enumerate(a[5]) if jj != j]

                    def wall(P):
                        w = [_loop_gap(P, outer)] + [_loop_gap(P, q) for q in inn]
                        w += [float(np.hypot(P[:, 0] - o[0], P[:, 1] - o[1]).min() - o[2]) for o in others]
                        return min(w)
                    if not Path(outer).contains_points(ring).all():
                        holes.append(h); kept += 1; continue
                    need = min(SHELL_T, wall(ring))
                    td = np.asarray(B16.teardrop(h[0], h[1], r, tuple(tip)))[:, :2]
                    best = None
                    for hh in np.arange(r * math.sqrt(2), r + 0.3 - 1e-9, -0.1):
                        nrm = np.array((-tip[1], tip[0]))
                        box = B16.ccw([tuple(c + tip * hh + nrm * 3 * r), tuple(c + tip * hh - nrm * 3 * r),
                                       tuple(c - tip * 3 * r - nrm * 3 * r), tuple(c - tip * 3 * r + nrm * 3 * r)])
                        P = np.asarray(B16.sh_clip([tuple(p) for p in td], box))
                        if Path(outer).contains_points(P).all() and not any(Path(q).contains_points(P).any() for q in inn) \
                                and wall(P) >= need - 1e-6:
                            best = (hh, P); break
                    if best is None:
                        holes.append(h); kept += 1; continue
                    loops.append(orient([(u, v, 0) for u, v in best[1]], False))
                    n += 1; flat += best[0] < r * math.sqrt(2) - 1e-6
                    walls.append(round(wall(best[1]), 2))
                ss[i] = ("rprism", (a[0], a[1], a[2], a[3], loops, holes), s[2])
            if n or kept:
                rec[pn] = dict(up=up, teardrops=n, flat_top=int(flat), kept_round=kept, min_wall=min(walls) if walls else None)
    return rec


# no support (owner 2026-11-28: support under a joint breaks it when pulled off), export_parts voxel check:
# * head_front (prints +x): the 45 deg gusset under each face plate screw boss (x 34.85..40) started in the air, 8 mm
#   from the web under the boss row (an island until x 40): web widened so its 45 deg underside runs from the bed
#   (seam plane x 13) to the boss corner, inside the boss height
# * torso_frame right shelf lip (3 mm flat ledge, no gusset like the left ledge has): 45 deg chamfer under it
# * torso_frame OpenCR posts: base (z ..227.5) and slotted post (227.5..) met on one plane, which the 1 mm voxel grid
#   read as an empty layer (2 x 22 mm2): the post reaches 0.05 into the base (shape unchanged, the board slot keeps its floor)
# * torso_frame shoulder bosses: teardrop point line 5 mm out of the wall -> flat 2 above the point on the free 2 mm
# Left as it is: torso cover dovetail stop (a 12.5 mm roof anchored on three sides: a bridge).
def no_support(links):
    out = {}
    hf = links["head"]["parts"]["head_front"]
    x_bed = min(build4.aabb(build4.sampled(x))[0][0] for x in hf)
    rec = []
    for i, x in enumerate(hf):
        a = x[1]
        if x[0] == "rprism" and a[0] == "z" and len(a[3]) == 3 and abs(a[1] - 446.5) < 0.01 and abs(a[2] - 453.5) < 0.01:
            xs = [q[0] for q in a[3]]; ys_ = [q[1] for q in a[3]]
            xt = max(xs)                                         # boss back face
            g = 1 if sum(ys_) > 0 else -1
            yt = min(ys_, key=abs)                               # boss corner toward the head centre
            web = next(w for w in hf if w[0] == "rprism" and w[1][0] == "z" and abs(w[1][1] - 445.0) < 0.01 and len(w[1][3]) == 3
                       and sum(q[1] for q in w[1][3]) * g > 0)     # the web under the boss row (45 deg underside)
            wx = max(q[0] for q in web[1][3])
            yw_c = g * min(abs(q[1]) for q in web[1][3] if abs(q[0] - wx) < 1e-6)    # its corner at the boss back face
            y0 = g * (max(abs(q[1]) for q in web[1][3]) - 0.4)   # 0.4 into the side wall layer (the web goes 0.8 in)
            yb = yt + g * (xt - x_bed)                            # 45 deg line through the boss corner, at the bed
            # the band between that line and the web's underside (0.1 into the web), 0.05 into the boss
            yh = lambda xx: yw_c + g * (wx - xx) + g * 0.1
            x_h0 = wx + 0.1 - (y0 - yw_c) / g
            hf[i] = PROFI("z", a[1], a[2], [(x_bed, y0, 0.0), (x_bed, yb, 0.0), (xt, yt, 0.0), (xt + 0.05, yt, 0.0),
                                            (xt + 0.05, yh(xt + 0.05), 0.0), (x_h0, y0, 0.0)], [], x[2])
            rec.append(dict(side=g, old=[(round(q[0], 2), round(q[1], 2)) for q in a[3]], bed=(round(x_bed, 2), round(yb, 2)), corner=(xt, yt), wall_y=round(y0, 2)))
    out["head_front_web"] = rec
    tf = links["torso"]["parts"]["torso_frame"]; rgb = tf[0][2]
    lips = [x for x in tf if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - 268.0) < 0.01 and abs(x[1][2] - 272.0) < 0.01
            and abs(max(abs(q[1]) for q in x[1][3]) - 55.0) < 0.01 and max(abs(q[1]) for q in x[1][3]) - min(abs(q[1]) for q in x[1][3]) < 3.01]
    out["shelf_lip"] = []
    for x in lips:
        xs = [q[0] for q in x[1][3]]; g = 1 if x[1][3][0][1] > 0 else -1
        yw, yt = g * 55.0, g * 52.0
        tf.append(PROFI("x", min(xs), max(xs), [(yw + g * 0.4, 268.05, 0.0), (yt, 268.05, 0.0), (yw + g * 0.4, 268.05 - 3.45, 0.0)], [], rgb))
        out["shelf_lip"].append(dict(x=(min(xs), max(xs)), y=(yw, yt), chamfer_z=(round(268.05 - 3.45, 2), 268.05)))
    n = 0
    for i, x in enumerate(tf):
        a = x[1]
        if x[0] == "rprism" and a[0] == "z" and abs(a[1] - 227.5) < 1e-6 and len(a[3]) == 8 and min(q[0] for q in a[3]) < -70:
            tf[i] = (x[0], (a[0], a[1] - 0.05, a[2], a[3], a[4], a[5]), x[2]); n += 1
    out["opencr_posts_overlap"] = n
    # shoulder bosses (y 50..55 inside the side walls, teardrop point down at z 296.1): the point line ran 5 mm from the
    # wall; the 2 mm next to the free face is cut flat 2 above the point (a 2 mm ledge on the rest of the boss, the round
    # part and the shaft hole untouched), the wall side reaches 0.05 into the wall (one solid on the voxel grid)
    out["shoulder_boss"] = []
    for i, x in enumerate(list(tf)):
        a = x[1]
        if x[0] == "rprism" and a[0] == "y" and abs(abs(a[1] + a[2]) / 2 - 52.5) < 0.01 and abs(a[2] - a[1] - 5.0) < 0.01 and len(a[3]) == 20:
            zt = min(q[0] for q in a[3])
            g = 1 if a[1] > 0 else -1
            k = tf.index(x)
            wall_side = (g * 52.0, g * 55.05); free = (g * 50.0, g * 52.05)
            tf[k] = PROFI("y", *wall_side, a[3], a[4], x[2], a[5])
            cut = B20._cut(PROFI("y", *free, a[3], a[4], x[2], a[5]), (0.0, 0.0, -1.0), -(zt + 2.0))
            tf.append(cut)
            out["shoulder_boss"].append(dict(y=g, point_z=round(zt, 2), free_face_flat_z=round(zt + 2.0, 2), shaft_hole_kept=len(cut[1][4]) + len(cut[1][5])))
    return out


# needless gaps (owner 2026-11-30: "too many needless gaps, support keeps getting in between"): print_tests/tools/gap_scan.py
# (downward faces with solid <= 6 mm below them in the print orientation) on the fused STLs; filled where nothing mates
# * torso_frame side walls: the lid hook windows (x c +- 3.2, z 308.6 .. 312, build14) have been empty since the lid screws
#   (lid_screws) -> closed (a 6.4 x 3.4 roof 3.4 above the window floor)
# * torso_frame side walls: bottom corners r 12 (x-z) over the pelvis plate: a slit 0 .. 0.5 under the arc, the 45 deg
#   part of the arc 0.4 .. 3 above the plate -> filled down to the plate top inside the plate outline (its r 20 corners),
#   45 deg up from the plate edge to the arc's 45 deg point, in 1 mm y slices (each takes the plate edge at its outer y)
# * head_front: the face bevel's inner 1 mm stair over each catch bar (bar top x 46, stair ledges x 47 .. 52, 1 .. 6 mm
#   above it, y 90 .. 96, z FZ +- 5) -> an 8 x 8 wedge on the bar top under the stair, vertical face at y 89.17 (the
#   ledges above x 54 are 8 mm and more over the bar: no trap); the face plate boss (y 70.5 +- 3.5) and plate (|y| <= 74.4)
#   stay clear
# * head_back nod servo pad (x -41 .. 2): front edge -> 3.5 so its two front case holes (x -0.75) get teardrops like the
#   back pair (wall to the edge 0.9 left them round: their round tops were the 0.5 mm flats at x 0.6)
# kept: cover dovetail entry flare (z 280 .. 283, 0.4 mm steps per 1 mm = 68 deg, self-supporting; it guides the cover
# onto the rail); ear disc seat / cup lid seams and single points on curved faces (< 3 mm2, mesh slivers)
CORNER_SLICE = 1.0          # torso frame corner fill: y slice (each slice takes the plate edge x at its outer y)
BEVEL_FILL = 8.0            # head_front wedge over the catch bars: y / x size (ledges up to x XB + BEVEL_FILL - 1 filled)
PAD_FRONT_X = 3.5           # head_back nod servo pad front edge (was 2)


def fill_gaps(links):
    rec = {}
    tf = links["torso"]["parts"]["torso_frame"]
    n = 0
    for i, x in enumerate(tf):
        a = x[1]
        if x[0] == "rprism" and a[0] == "y" and a[4] and min(abs(a[1]), abs(a[2])) >= 55.0 - 1e-6 and max(abs(a[1]), abs(a[2])) <= 60.0 + 1e-6:
            keep = [l for l in a[4] if sorted({round(p[0], 3) for p in l}) != [308.6, 312.0]]
            n += len(a[4]) - len(keep)
            tf[i] = (x[0], (a[0], a[1], a[2], a[3], keep, a[5]), x[2])
    assert n == 8, n                                   # 2 windows x 2 sides x 2 layers (yaw_counterbores split)
    rec["lid_hook_windows_closed"] = n // 2
    # wall bottom corners (wall outline rrect z 235 .. 330, x -65 .. 50, r 12) over the pelvis plate (z .. 235, x -65 .. 50,
    # |y| <= 62, r 20 corners)
    pl = [x for x in tf if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][2] - 235.0) < 1e-6 and len(x[1][3]) == 4
          and sorted({round(p[0], 3) for p in x[1][3]}) == [-65.0, 50.0] and {round(p[2], 3) for p in x[1][3]} == {20.0}]
    assert len(pl) == 1
    R, RP, z0 = 12.0, 20.0, 235.0
    k = R / math.sqrt(2)
    fills = []
    for s in (1, -1):
        for xw, sx in ((50.0, 1), (-65.0, -1)):        # wall end x, outward direction
            xa = xw - sx * R                           # arc centre x (z 247)
            xpc = xw - sx * RP                         # plate corner centre x (|y| 42)
            xt, zt = xa + sx * k, z0 + R - k           # arc 45 deg point
            for yi in np.arange(55.0, 60.0 - 1e-9, CORNER_SLICE):
                yo = yi + CORNER_SLICE
                xe = xpc + sx * math.sqrt(RP ** 2 - (yo - (62.0 - RP)) ** 2)     # plate edge at |y| yo
                assert sx * (xt - xe) > 0, (xe, xt)
                zl = z0 + sx * (xt - xe)
                P = [(z0, xa - sx * 1.0), (z0, xe), (zl, xt)]
                P += [(zt, xt), (zt, xa - sx * 1.0)] if zl < zt else [(zl, xa - sx * 1.0)]
                y0, y1 = sorted((s * yi, s * yo))
                tf.append(PROFI("y", y0, y1, [(u, v, 0) for u, v in P], [], PRINT))
                fills.append(dict(y=(y0, y1), x_plate_edge=round(xe, 2), z45=round(zl, 2)))
    rec["frame_corner_fill"] = dict(slices=len(fills), arc_45deg=(round(xt, 2), round(zt, 2)), detail=fills)
    # head_front: wedge on each catch bar under the bevel stair
    hf = links["head"]["parts"]["head_front"]
    XB, FZ = B14.XB, B14.FZ
    rings = sorted([x for x in hf if x[0] == "rprism" and x[1][0] == "x" and len(x[1][4]) == 1 and XB - 1e-6 <= x[1][1]
                    and x[1][2] <= XB + BEVEL_FILL + 1e-6 and abs(x[1][2] - x[1][1] - 1.0) < 1e-6], key=lambda x: x[1][1])
    yi = [max(p[0] for p in x[1][4][0]) for x in rings]          # inner loop half width (u = y) per 1 mm ring
    assert len(rings) == BEVEL_FILL and all(abs(yi[j] - yi[0] + j) < 1e-6 for j in range(len(yi))), yi
    y_top, y_low = yi[0] + 1.0, yi[0] + 1.0 - BEVEL_FILL       # 45 deg line through the step corners, 1 mm into the rings
    bars = [x for x in hf if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - (FZ - 5)) < 1e-6 and abs(x[1][2] - (FZ + 5)) < 1e-6
            and len(x[1][3]) == 4 and abs(max(p[0] for p in x[1][3]) - XB) < 1e-6]
    assert len(bars) == 2, len(bars)
    for x in bars:
        s = 1 if sum(p[1] for p in x[1][3]) > 0 else -1
        assert min(abs(p[1]) for p in x[1][3]) < y_low and max(abs(p[1]) for p in x[1][3]) > y_top
        hf.append(PROFI("z", FZ - 5, FZ + 5, [(XB - 0.05, s * y_low, 0), (XB + BEVEL_FILL, s * y_low, 0),
                                              (XB - 0.05, s * (y_top + 0.05), 0)], [], x[2]))
    rec["head_front_bevel_wedge"] = dict(x=(XB, XB + BEVEL_FILL), y=(round(y_low, 2), round(y_top, 2)), z=(FZ - 5, FZ + 5))
    # head_back nod servo pad front edge
    hb = links["head"]["parts"]["head_back"]
    n = 0
    for i, x in enumerate(hb):
        a = x[1]
        if x[0] == "rprism" and a[0] == "z" and sorted({round(p[0], 3) for p in a[3]}) == [-41.0, 2.0] and abs(a[1] - 366.2) < 0.05:
            hb[i] = (x[0], (a[0], a[1], a[2], [(PAD_FRONT_X if abs(p[0] - 2.0) < 1e-6 else p[0],) + tuple(p[1:]) for p in a[3]],
                            a[4], a[5]), x[2]); n += 1
    assert n == 1, n
    rec["nod_pad_front_x"] = (2.0, PAD_FRONT_X)
    return rec


def build_model():
    LOG.clear()
    saved = (B14.hook, B14.cover_channel, B14.frame_rail, dict(B14.RAIL_X))
    B14.hook, B14.cover_channel, B14.frame_rail = _hook, _cover_channel, _frame_rail
    B14.RAIL_X.update(RAIL_X)
    try:
        links, joints, fasteners = BH.build_model()
    finally:
        B14.hook, B14.cover_channel, B14.frame_rail = saved[:3]
        B14.RAIL_X.update(saved[3])
    LOG["tongue"] = tongue(links)
    LOG["shorts_flange"] = shorts_flange(links)
    LOG["lid_back"] = lid_back(links)
    LOG["lid_screws"] = lid_screws(links)
    LOG["face_screws"] = face_screws(links)
    LOG["seam_screws"] = seam_screws(links)
    LOG["inserts"] = inserts(links)
    LOG["yoke_screws"] = yoke(links)
    LOG["nod_crank"] = nod_crank_xl(links)
    LOG["yaw_side_screws"] = yaw_side_screws(links)
    LOG["yaw_counterbores"] = yaw_counterbores(links)
    LOG["shell_walls"] = shell_walls(links)
    LOG["shorts_notches"] = shorts_notches(links)
    LOG["shorts_hole_corners"] = shorts_hole_corners(links)
    LOG["lid_plug_split"] = lid_plug_split(links)
    LOG["lid_boss_clear"] = lid_boss_clear(links)
    LOG["camera_cable_slots"] = camera_cable_slots(links)
    LOG["no_support"] = no_support(links)
    LOG["fill_gaps"] = fill_gaps(links)
    LOG["teardrops"] = teardrops(links, body_names())
    return links, joints, fasteners


def body_names():
    """torso / head printed parts this file writes (rows of out20/print_parts/parts.json)"""
    return [r["part"] for r in json.load(open(os.path.join(PART_DIR, "parts.json")))
            if r["link"] in BODY_LINKS and not r["part"].startswith("arm_") and r["part"] not in FROZEN + GONE]


GONE = ("shelf_pins",)        # now steel dowels (shelf_dowels_3mm)
UP = {"antenna_L": ("+x", "주황색. 납작한 면을 바닥에 눕혀서. 귀 구멍에 접착"),
      "antenna_R": ("+x", "주황색. 납작한 면을 바닥에 눕혀서. 귀 구멍에 접착"),
      "nod_crank": ("-y", "구조색. 팔 면(카운터보어 쪽)을 바닥에. XL430 혼에 M2 x 5 네 개"),
      "neck_yoke": ("+z", "남색. 688 베어링 2개 손으로 밀어 넣고 고정제, M2.5 x 10 네 개로 뚜껑에")}


def export_body(links, names):
    """write the torso / head printed parts like export_parts.py (same print direction as parts.json), update their
    parts.json rows in place"""
    sys.argv = sys.argv[:1] + ["build21_body", PART_DIR]
    import export_parts as EP, printcheck, build4
    from scipy import ndimage
    table = json.load(open(os.path.join(PART_DIR, "parts.json")))
    table = [r for r in table if r["part"] not in GONE]
    rows = {r["part"]: r for r in table}
    for pn, (up, note) in UP.items():
        rows[pn].update(up=up, note=note)
    done = []
    for ln, pn, sol in printcheck.printed_parts(links):
        if pn not in names:
            continue
        up = rows[pn]["up"]
        rs = [EP.rot_solid(s, EP.ROT[up]) for s in sol]
        bbs = [build4.aabb(build4.sampled(s)) for s in rs]
        lo = [min(b[i][0] for b in bbs) for i in range(3)]
        hi = [max(b[i][1] for b in bbs) for i in range(3)]
        rs = [EP.rot_solid(s, np.eye(3), (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2])) for s in rs]
        h = 0.6 if max(b - a for a, b in zip(lo, hi)) < 90 else 1.0
        V, _ = printcheck.voxelize(rs, h)
        need, _ = printcheck.overhang(V[ndimage.find_objects(V.astype(int))[0]], h)
        build4.write({pn: {"origin": (0, 0, 0), "parts": {pn: rs}}}, os.path.join(PART_DIR, f"{pn}.stp"))
        rows[pn].update(link=ln, size_mm="x".join(str(round(b - a)) for a, b in zip(lo, hi)), support_mm2=round(need),
                        volume_cm3=round(sum(build4.volume(s) for s in sol) / 1000, 1),
                        colours=sorted({tuple(round(c, 2) for c in s[2]) for s in sol}))
        done.append(pn)
    with open(os.path.join(PART_DIR, "parts.json"), "w") as f:
        json.dump(table, f, indent=1, ensure_ascii=False)
    return done


if __name__ == "__main__":
    links, joints, fasteners = build_model()
    names = body_names()
    done = export_body(links, names)
    LOG["written"] = done
    LOG["missing"] = sorted(set(names) - set(done))
    json.dump(LOG, open(os.path.join(PART_DIR, "..", "build21_body_log.json"), "w"), indent=1, default=str)
    print(json.dumps({k: v for k, v in LOG.items() if k != "hooks"}, indent=1, default=str))
    print("hooks", len(LOG.get("hooks", [])))
