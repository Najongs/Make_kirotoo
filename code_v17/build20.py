"""v20 = v19 + hip roll (layout B of sim/walk/hiproll/HIPROLL_STUDY.md) + servo assignment + generous fits.

Hip roll (layout B, roll axis meets the pitch axis at z 185, leg length and hip spacing +-40 unchanged)
  * chain: hip yaw -> hip roll (axis x, new link <S>_hip_roll_link, origin (0, ys, 185)) -> hip pitch
  * the roll servo (XM430-W350) lies behind the pitch servo, horn forward (+x) on the roll axis; it sits in the hip
    yaw link between two side plates (case screws) under a rear block that joins the yaw top plate
  * the roll output is two plates on the pitch servo case: the back plate takes the roll horn (4 x M2, square
    pattern so it misses the pitch servo case screws), the front plate turns on a steel pin d 4 pressed into a front
    pillar of the yaw link; both plates are the pitch servo clamp walls of v19 (case screws 3, 4 / 13, 14)
  * the yaw top plate is a narrow spine (+-8 mm) where the rolling parts pass, full width only under the hub
  * the yaw hub gets the 4 yaw horn screws (M2 from below, counterbored, 4 mm flange)
  * a navy cover (snap barbs under the side plates) hides the roll servo behind the hip
Servos: XM430 hip roll / hip pitch / knee / ankle roll, XC430 ankle pitch, XL430 hip yaw / arms / head nod
Fits (no more test prints): pockets >= 0.35 per side (v19 0.425 kept), one-sided seats 0.3, 0.5 mm stepped entry
relief on pocket walls, CASE_HOLE_D 3.2 (coupon v2 2.7 -> 3.2, owner 2026-12-01: printed M2.5 case holes came out
closed on the low-res printer), HORN_HOLE_D 2.4 [estimate], press fits +0.1 per side,
snap / sliding gaps >= 0.25.
"""
import os, json, math, re
os.environ.setdefault("KITORU_CASE_HOLE_D", "3.2")
os.environ.setdefault("KITORU_HORN_HOLE_D", "2.4")
import numpy as np
import build19 as B19
from build19 import *          # noqa
import build4, geom4
from build import IDX, UVI, STEEL
from build4 import CYL
import build18 as B18
from build6 import PROFI
from shapes import rrect, annulus_sector, orient
import x430_holes as X
import servo_fit as SF

ROLL_Z = 185.0
PITCH_GAP = 0.425           # pitch servo clamp gap (v19)
ROLL_GAP = 0.425            # roll servo side plate gap
PL = 3.85                   # plate thickness
SEAT_GAP = 0.3              # one-sided seats
POCKET_MIN = 0.35
ENTRY_RELIEF = 0.5
FIT_PLUS = 0.1              # press fits, per side
SNAP_MIN = 0.25
NAVY = (0.05, 0.19, 0.38)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out20")
LOG = {}
SERVO_KIND = {"hip_yaw": "XL430-W250", "hip_roll": "XM430-W350", "hip_pitch": "XM430-W350", "knee": "XM430-W350",
              "ankle_pitch": "XC430-W240", "ankle_roll": "XM430-W350", "arm_swing": "XL430-W250"}


def _ring(cu, cv, r):
    return rrect(cu - r, cu + r, cv - r, cv + r, r)


def _diag(cu, cv, r=8.0):
    d = r / math.sqrt(2)
    return [(cu + d, cv + d), (cu - d, cv + d), (cu + d, cv - d), (cu - d, cv - d)]


def _clip_v(outer, vmax):
    """profile loop [(u, v, r)] clipped to v <= vmax (vertex polygon, radii kept, new corners r 0)"""
    P = [(u, v) for u, v, _ in outer]; rad = {(round(u, 6), round(v, 6)): r for u, v, r in outer}
    P = B18._clip(P, 0.0, 1.0, vmax)
    return [(u, v, rad.get((round(u, 6), round(v, 6)), 0.0)) for u, v in P]


PILLAR_Z0 = 160.0           # front pillar bottom (thigh / knee servo arc about the pitch axis passes 8 mm below)
SKIRT_Z0 = 205.0            # shorts skirt bottom: yaw bracket parts beyond r 25 of the yaw axis stay 1 mm below it


def hip_roll(links, joints, side):
    s = -1 if side == "R" else 1
    ys = 40.0 * s
    Y = links[f"{side}_hip_yaw_link"]["parts"]
    yb = Y[f"{side}_hip_yaw_bracket"]
    roll = {"origin": (0.0, ys, ROLL_Z), "parts": {}}
    R = roll["parts"]
    # ---- pitch servo + its clamp walls move to the roll link; walls cut to z 197 (they must pass under the spine)
    R[f"{side}_hip_pitch_servo_XM430"] = Y.pop(f"{side}_hip_pitch_servo_XM430")
    walls = [x for x in yb if x[0] == "rprism" and x[1][0] == "x"]
    back = next(x for x in walls if x[1][2] < 0); front = next(x for x in walls if x[1][1] > 0)
    hr = B19.HORN_HOLE_D / 2
    for nm, w in (("back", back), ("front", front)):
        ax, a0, a1, outer, inn, holes = w[1]
        o2 = _clip_v(outer, 197.0)
        holes = [h for h in holes if h[1] + h[2] < 197.0]
        if nm == "back":       # roll horn: square pattern at r 8 + centre clearance
            holes = holes + [(ys + 8.0, ROLL_Z, hr), (ys - 8.0, ROLL_Z, hr), (ys, ROLL_Z + 8.0, hr), (ys, ROLL_Z - 8.0, hr), (ys, ROLL_Z, 2.5)]
        else:                  # roll pin bore (d 4 pin, running clearance 0.25 per side)
            holes = holes + [(ys, ROLL_Z, 2.25)]
        R[f"{side}_hip_roll_plate_{nm}"] = [PROFI(ax, a0, a1, o2, inn, w[2], holes)]
    # ---- roll servo (case box like the other X430 boxes), horn / idler on the roll link
    ox = back[1][1] - 0.3 - 20.9            # horn face 0.3 behind the back plate
    sv = [x for x in R[f"{side}_hip_pitch_servo_XM430"]][0]
    rgb_servo = sv[2]
    Y[f"{side}_hip_roll_servo_XM430"] = [PROFI("x", ox - 17.0, ox + 17.0, rrect(ys - 14.25, ys + 14.25, ROLL_Z - 35.25, ROLL_Z + 11.25, 3.25), [], rgb_servo)]
    horn_rgb = links["R_thigh"]["parts"]["R_hip_pitch_horn"][0][2]
    R[f"{side}_hip_roll_horn"] = [CYL((ox + 17.0, ys, ROLL_Z), "x", 10.25, 3.9, horn_rgb)]
    R[f"{side}_hip_roll_idler"] = [CYL((ox - 17.0, ys, ROLL_Z), "-x", 10.25, 3.0, horn_rgb)]
    # ---- yaw link: hub with horn screws, top plate (centre + spine), rear block, side plates, front pillar, pin
    rgb = yb[1][2]
    cb = [(x, y, 2.3) for x, y in _diag(0.0, ys)] + [(0.0, ys, 2.5)]      # counterbores / centre clearance
    sc = [(x, y, hr) for x, y in _diag(0.0, ys)] + [(0.0, ys, 2.5)]
    hub_r = 12.5 - FIT_PLUS
    xr0 = ox - 17.0 - 3.0 - 1.8                 # behind the idler
    pf0 = front[1][2] + 0.5                     # front pillar starts 0.5 in front of the front plate
    side_out = (ys - 14.25 - ROLL_GAP - PL, ys - 14.25 - ROLL_GAP)
    side_in = (ys + 14.25 + ROLL_GAP, ys + 14.25 + ROLL_GAP + PL)
    y_lo, y_hi = side_out[0], side_in[1]
    win = [(178.0, xr0, 0.0), (178.0, ox - 8.0, 0.0), (164.0, ox - 8.0, 0.0), (164.0, xr0, 0.0)]   # cable notch to the back
    def side_plate(y0, y1):
        # closed cable window (bridged roof prints without support; the plug 9.5 x 7.1 passes the 14 x 12 window)
        o = rrect(150.0, 201.0, xr0, ox + 14.0, 1.0)
        return PROFI("y", y0, y1, o, [rrect(164.0, 178.0, xr0 + 1.5, ox - 8.0, 1.0)], rgb)
    yb_new = [PROFI("z", 213.0, 228.0, _ring(0.0, ys, hub_r), [], rgb, cb),
              PROFI("z", 228.0, 232.1, _ring(0.0, ys, hub_r), [], rgb, sc),
              PROFI("z", 201.0, 213.0, rrect(-13.0, 13.0, ys - 12.5, ys + 12.5, 3.0), [], rgb, cb),
              PROFI("z", 201.0, 213.0, rrect(-20.0, pf0 + 3.5, ys - 8.0, ys + 8.0, 2.0), [], rgb, cb),
              PROFI("z", 196.75, SKIRT_Z0 - 1.0, rrect(xr0, -19.0, y_lo, y_hi, 2.0), [], rgb),
              side_plate(*sorted(side_out)), side_plate(*sorted(side_in)),
              PROFI("x", pf0, pf0 + 3.5, rrect(ys - 8.0, ys + 8.0, PILLAR_Z0, 201.0, 1.0), [], rgb, [(ys, ROLL_Z, 2.0)])]
    Y[f"{side}_hip_yaw_bracket"] = yb_new
    px0 = front[1][1] + 0.25                    # pin from just inside the front plate to the pillar's front face
    Y[f"{side}_hip_roll_pin_4mm"] = [CYL((px0, ys, ROLL_Z), "x", 2.0, pf0 + 3.5 - px0, STEEL)]
    # ---- cover (navy) around the roll servo, snap barbs under the side plates
    yo, yi = ys - 14.25 - ROLL_GAP - PL, ys + 14.25 + ROLL_GAP + PL     # side plate outer faces (R: yo < yi)
    lo_y, hi_y = min(yo, yi), max(yo, yi)
    cx0, cx1 = xr0 - 0.5 - 1.5, ox + 14.0
    cov = [PROFI("x", cx0, cx0 + 1.5, rrect(lo_y - 2.0, hi_y + 2.0, 146.0, 201.0, 1.0), [], NAVY),
           PROFI("y", lo_y - 2.0, lo_y - 0.5, rrect(146.0, 201.0, cx0, cx1, 1.0), [], NAVY),
           PROFI("y", hi_y + 0.5, hi_y + 2.0, rrect(146.0, 201.0, cx0, cx1, 1.0), [], NAVY),
           PROFI("z", 146.0, 147.5, rrect(cx0, cx1, lo_y - 2.0, hi_y + 2.0, 1.0), [], NAVY),
           # barbs: 1.2 mm under the side plates (bottom z 150), 0.3 below them
           PROFI("y", lo_y - 0.5, lo_y + 1.0, rrect(148.5, 149.7, ox - 10.0, ox + 2.0, 0.3), [], NAVY),
           PROFI("y", hi_y - 1.0, hi_y + 0.5, rrect(148.5, 149.7, ox - 10.0, ox + 2.0, 0.3), [], NAVY)]
    Y[f"{side}_hip_cover"] = cov
    links[f"{side}_hip_roll_link"] = roll
    # ---- joints
    for j in joints:
        if j["name"] == f"{side}_hip_pitch":
            j["parent"] = f"{side}_hip_roll_link"
            j["upper_deg"] = 5.0          # v20 trims: +16.9 at roll 0, but only 5-10 at roll -15..-20 (ranges v20 pair map)
    # roll range (hiproll_range_v20, design solids): self contact at -23 / +23 (outward 23 - 5 = 18); inward
    # (R +, L -) the feet come within 3 mm of the other leg past +2 deg (feet 11 mm apart at zero)
    lo_r, hi_r = (-18.0, 2.0) if side == "R" else (-2.0, 18.0)
    k = next(i for i, j in enumerate(joints) if j["name"] == f"{side}_hip_yaw")
    joints.insert(k + 1, {"name": f"{side}_hip_roll", "parent": f"{side}_hip_yaw_link", "child": f"{side}_hip_roll_link",
                          "axis": "x", "point_mm": (0.0, ys, ROLL_Z), "lower_deg": lo_r, "upper_deg": hi_r,
                          "actuator": "XM430-W350"})
    return dict(side=side, roll_servo_x=(round(ox - 17, 2), round(ox + 17, 2)), horn_face_x=round(ox + 20.9, 2),
                side_plates_y=[side_out, side_in], front_pillar_x=(round(pf0, 2), round(pf0 + 3.5, 2)), cover_x=(round(cx0, 2), round(cx1, 2)))


# ---------------------------------------------------------------- hip roll, layout A (owner 2026-11-26)
LAYOUT = os.environ.get("KITORU_HIPROLL", "A")
# layout A stack: roll servo top 0.3 under the yaw plate (z 210), roll axis 11.25 below its top; its bottom corners
# sweep r = hypot(35.25, 14.25) = 38.02 about the roll axis; U bracket bottom plate (3.0) 1.0 below that circle;
# pitch servo top 0.3 under the plate, pitch axis 11.25 below the pitch servo top.  (Without the bottom plate the
# stack is 3.3 mm shorter, 36.8, but the U falls apart into a front and a back half held only by the servo cases.)
ROLL_CLEAR = 1.0
U_PLATE = 3.0
WALL_PLUS = 2.0             # hip pitch clamp walls in the U bracket: 3.85 -> 5.85
_ZR_A = 210.0 - 0.3 - 11.25
LEG_EXTRA_MIN = math.ceil((185.0 - (_ZR_A - math.hypot(35.25, 14.25) - ROLL_CLEAR - U_PLATE - SEAT_GAP - 11.25)) * 100) / 100
_le = os.environ.get("LEG_EXTRA_MM", "min")
LEG_EXTRA_MM = LEG_EXTRA_MIN if _le == "min" else float(_le)       # hip pitch axis drop below v19 (A)
assert LEG_EXTRA_MM >= LEG_EXTRA_MIN - 1e-6, f"LEG_EXTRA_MM {LEG_EXTRA_MM} < minimum {LEG_EXTRA_MIN}"
THIGH_EXTRA_MM = float(os.environ.get("THIGH_EXTRA_MM", "20"))     # thigh longer (hip pitch -> knee); kit 2026-11-26: +20
SHANK_EXTRA_MM = float(os.environ.get("SHANK_EXTRA_MM", "20"))     # shank longer (knee -> ankle); kit 2026-11-26: +20
# hip half width (owner 2026-12-06, re-print "light bundle", sim/redesign/run_hipwidth.py + sim/tests/shape_contact_hipwidth.py):
# the passes below are written for +-40; build_model builds at +-40 and then moves each leg (hip yaw link and below,
# with the yaw servo / 6805 bearing in the torso) in by 40 - HIP_HALF_MM (hip_narrow). The feet stay where they are:
# the sole goes out by FOOT_OUT_MM = 10 + (40 - HIP_HALF_MM), so the two feet keep their spacing (sole centres +-50).
HIP_HALF_MM = float(os.environ.get("HIP_HALF_MM", "36"))      # owner 2026-12-06: 36 (yaw range +-16.5 accepted)
HIP_IN_MM = 40.0 - HIP_HALF_MM
FOOT_OUT_MM = float(os.environ.get("FOOT_OUT_MM", str(10.0 + HIP_IN_MM)))   # foot sole moved outward (inward hip roll room);
# 10: walking check e 0 / 10 / 15 / 20 mm -> usable 0.108 / 0.108 / 0.108 / none m/s, margin 9.7 / 10.2 / 5.9 mm
# (that check moved the feet apart with the hips at +-40; here the feet stay and only the ankle roll lever grows)
SHANK_SHELL_IN = float(os.environ.get("SHANK_SHELL_IN", "27"))   # shank shell kept within this of the leg centre on the inner side (was 30.5: inner wall)
LIFT_MM = (LEG_EXTRA_MM if LAYOUT == "A" else 0.0) + THIGH_EXTRA_MM + SHANK_EXTRA_MM    # feet below z 0 by this
LOWER = ("thigh", "shank", "ankle_link", "foot")


def _shift_link(L, dz):
    L["origin"] = tuple(L["origin"][:2]) + (L["origin"][2] + dz,)
    for pn, ss in L["parts"].items():
        L["parts"][pn] = [build4.to_local(x, (0.0, 0.0, -dz)) for x in ss]


def hip_roll_A(links, joints, side):
    """layout A (serial): roll servo upright under the yaw plate (horn axis x, horn forward), roll output = U bracket
    (front plate on the horn, back plate on the idler, bottom plate) that carries the hip pitch clamp walls; the
    pitch axis and the whole leg below move down by LEG_EXTRA_MM."""
    s = -1 if side == "R" else 1
    ys = 40.0 * s
    dz = -LEG_EXTRA_MM
    Y = links[f"{side}_hip_yaw_link"]["parts"]
    yb = Y[f"{side}_hip_yaw_bracket"]
    rgb = yb[1][2]
    hr = B19.HORN_HOLE_D / 2
    # ---- roll servo: top 0.3 under the yaw plate (z 210-213), horn 11.25 below its top
    top = 210.0 - SEAT_GAP
    zr = top - 11.25
    sv = Y[f"{side}_hip_pitch_servo_XM430"][0]
    Y[f"{side}_hip_roll_servo_XM430"] = [PROFI("x", -17.0, 17.0, rrect(ys - 14.25, ys + 14.25, zr - 35.25, zr + 11.25, 3.25), [], sv[2])]
    # ---- roll link: U bracket + pitch servo + clamp walls (moved down)
    roll = {"origin": (0.0, ys, zr), "parts": {}}
    R = roll["parts"]
    horn_rgb = links["R_thigh"]["parts"]["R_hip_pitch_horn"][0][2]
    R[f"{side}_hip_roll_horn"] = [CYL((17.0, ys, zr), "x", 10.25, 3.9, horn_rgb)]
    R[f"{side}_hip_roll_idler"] = [CYL((-17.0, ys, zr), "-x", 10.25, 3.0, horn_rgb)]
    zp = 185.0 + dz
    pt = zp + 11.25                                    # pitch servo top
    plate_bot, plate_top = pt + SEAT_GAP, pt + SEAT_GAP + U_PLATE
    r_corner = math.hypot(35.25, 14.25)                # roll servo bottom corner about the roll axis
    clear = zr - r_corner - plate_top
    assert clear >= ROLL_CLEAR - 1e-3, f"LEG_EXTRA_MM {LEG_EXTRA_MM}: roll servo corner clears the U plate by {clear:.2f} mm only"
    R[f"{side}_hip_pitch_servo_XM430"] = [build4.to_local(x, (0.0, 0.0, -dz)) for x in Y.pop(f"{side}_hip_pitch_servo_XM430")]
    walls = [x for x in yb if x[0] == "rprism" and x[1][0] == "x"]
    ub = []
    for w in walls:
        w2 = build4.to_local(w, (0.0, 0.0, -dz))
        ax, a0, a1, outer, inn, holes = w2[1]
        # clamp walls 2 mm thicker outward (walking bending at the wall foot 5.8 -> ~3.8 MPa, sim/robust strength)
        a0, a1 = (a0, a1 + WALL_PLUS) if a0 > 0 else (a0 - WALL_PLUS, a1)
        o2 = _clip_v(outer, plate_bot + 0.5)
        ub.append(PROFI(ax, a0, a1, o2, inn, w[2], [h for h in holes if h[1] + h[2] < plate_bot - 1.2]))
    xf0, xb1 = 17.0 + 3.9, -17.0 - 3.0                  # horn face / idler face
    # U plates 32 wide below the roll axis (walking bending 9.7 -> ~4 MPa, sim/robust strength), tapering to the
    # 21 wide rounded top above it: every point stays under z 212 at roll +-35 (shorts block from z 213 at x >= 20)
    up = [(ys - 16.0, plate_bot, 0.0), (ys + 16.0, plate_bot, 0.0), (ys + 16.0, zr + 2.5, 0.0), (ys + 10.5, zr + 6.5, 0.0),
          (ys + 10.5, zr + 10.5, 4.0), (ys - 10.5, zr + 10.5, 4.0), (ys - 10.5, zr + 6.5, 0.0), (ys - 16.0, zr + 2.5, 0.0)]
    hd = [(y, z, hr) for y, z in _diag(ys, zr)] + [(ys, zr, 2.5)]
    ub += [PROFI("x", xf0, xf0 + PL, up, [], rgb, hd),                       # front plate on the horn
           PROFI("x", xb1 - PL, xb1, up, [], rgb, hd),                       # back plate on the idler
           PROFI("z", plate_bot, plate_top, rrect(xb1 - PL, xf0 + PL, ys - 17.5, ys + 17.5, 2.0), [], rgb)]   # bottom plate
    R[f"{side}_hip_roll_bracket"] = ub
    links[f"{side}_hip_roll_link"] = roll
    # ---- yaw link: hub + plate z 210-213 + side plates gripping the roll servo
    cb = [(x, y, 2.3) for x, y in _diag(0.0, ys)] + [(0.0, ys, 2.5)]       # counterbores (driver from below)
    sc = [(x, y, hr) for x, y in _diag(0.0, ys)] + [(0.0, ys, 2.5)]       # M2 yaw horn screws
    hub = [PROFI("z", 213.0, 228.0, _ring(0.0, ys, 12.5 - FIT_PLUS), [], rgb, cb),
           PROFI("z", 228.0, 232.1, _ring(0.0, ys, 12.5 - FIT_PLUS), [], rgb, sc)]
    yin = 14.25 + PITCH_GAP
    Y[f"{side}_hip_yaw_bracket"] = hub + [
        PROFI("z", 210.0, 213.0, rrect(-19.0, 19.0, ys - yin - PL, ys + yin + PL, 2.0), [], rgb, cb),
        PROFI("y", ys - yin - PL, ys - yin, rrect(166.0, 213.0, -17.0, 17.0, 1.0), [], rgb),
        PROFI("y", ys + yin, ys + yin + PL, rrect(166.0, 213.0, -17.0, 17.0, 1.0), [], rgb)]
    # ---- the leg below the pitch axis moves down
    for k in LOWER:
        _shift_link(links[f"{side}_{k}"], dz)
    names = [f"{side}_hip_pitch", f"{side}_knee", f"{side}_ankle_pitch", f"{side}_ankle_roll"]
    for j in joints:
        if j["name"] in names:
            p = j["point_mm"]; j["point_mm"] = (p[0], p[1], p[2] + dz)
        if j["name"] == f"{side}_hip_pitch":
            j["parent"] = f"{side}_hip_roll_link"
            j["lower_deg"], j["upper_deg"] = -80.0, 30.0
    k = next(i for i, j in enumerate(joints) if j["name"] == f"{side}_hip_yaw")
    lo_r, hi_r = (-25.0, 2.0) if side == "R" else (-2.0, 25.0)
    joints.insert(k + 1, {"name": f"{side}_hip_roll", "parent": f"{side}_hip_yaw_link", "child": f"{side}_hip_roll_link",
                          "axis": "x", "point_mm": (0.0, ys, zr), "lower_deg": lo_r, "upper_deg": hi_r, "actuator": "XM430-W350"})
    return dict(side=side, layout="A", leg_extra_mm=LEG_EXTRA_MM, leg_extra_min_mm=LEG_EXTRA_MIN, roll_axis_z=round(zr, 2),
                pitch_axis_z=round(zp, 2), u_plate_z=(round(plate_bot, 2), round(plate_top, 2)), roll_corner_clear_mm=round(clear, 2))


def _stretch(sol, zc, d):
    """lower everything of a solid below z = zc by d (a solid that crosses zc gets longer)"""
    kind, a, rgb = sol
    if kind == "cyl":
        c = a[0]
        return (kind, ((c[0], c[1], c[2] - d),) + tuple(a[1:]), rgb) if c[2] < zc else sol
    if kind != "rprism":
        raise ValueError(kind)
    axn, a0, a1, outer, inn, holes = a
    if axn == "z":
        if a1 <= zc:
            return (kind, (axn, a0 - d, a1 - d, outer, inn, holes), rgb)
        return (kind, (axn, a0 - d, a1, outer, inn, holes), rgb) if a0 < zc else sol
    k = 1 if axn == "x" else 0                      # index of z in the outline (x -> (y, z), y -> (z, x))
    mv = lambda q: tuple((c - d if (j == k and q[k] < zc) else c) for j, c in enumerate(q))
    return (kind, (axn, a0, a1, [mv(q) for q in outer], [[mv(q) for q in l] for l in inn], [mv(h) for h in holes]), rgb)


def shank_plates_wider(links):
    """shank knee horn plates (y-plates, x +-12, v19 z 88-122) -> x +-16: walking bending at the knee end 7.7 -> ~4.5 MPa
    (sim/robust strength); the thigh parts that turn past them stay at |y - c| <= 17 or >= 30 mm from the knee axis"""
    out = []
    for side in ("R", "L"):
        ss = links[f"{side}_shank"]["parts"][f"{side}_shank_frame"]
        for i, x in enumerate(ss):
            a = x[1]
            if x[0] == "rprism" and a[0] == "y" and sorted({round(q[1], 3) for q in a[3]}) == [-12.0, 12.0]:
                o = [(q[0], 16.0 if q[1] > 0 else -16.0) + tuple(q[2:]) for q in a[3]]
                ss[i] = (x[0], (a[0], a[1], a[2], B18._fit_radii(o), a[4], a[5]), x[2]); out.append((side, i))
    return out


def horn_holes_axial(links):
    """XL430 / XC430 horn and idler: the M2 taps sit on PCD 16 at 0 / 90 deg to the case axes (the 45 deg spots are
    untapped 1.7 holes; sim/walk/allxl XL-430_new.stp).  Every set of 4 equal holes on the 45 deg square of half
    diagonal 8 (screws and their counterbores) is turned 45 deg about its centre."""
    d = 8.0 / math.sqrt(2)
    n = 0
    for ln, L in links.items():
        for pn, ss in L["parts"].items():
            for i, x in enumerate(ss):
                if x[0] != "rprism" or len(x[1][5]) < 4:
                    continue
                a = x[1]; H = list(a[5]); done = set()
                for k, h in enumerate(H):
                    if k in done:
                        continue
                    cu, cv = h[0] - d, h[1] - d                 # h as the (+d, +d) corner
                    want = [(cu + d, cv + d), (cu - d, cv + d), (cu + d, cv - d), (cu - d, cv - d)]
                    idx = []
                    for wu, wv in want:
                        m = next((j for j, g in enumerate(H) if j not in done and abs(g[0] - wu) < 0.02 and abs(g[1] - wv) < 0.02
                                  and abs(g[2] - h[2]) < 1e-6), None)
                        idx.append(m)
                    if None in idx:
                        continue
                    for j, (nu, nv) in zip(idx, [(cu, cv + 8.0), (cu - 8.0, cv), (cu + 8.0, cv), (cu, cv - 8.0)]):
                        H[j] = (nu, nv) + tuple(H[j][2:]); done.add(j)
                    n += 1
                if done:
                    poly = [(q[0], q[1]) for q in a[3]]
                    def pin(u, v):
                        c = False
                        for (u1, v1), (u2, v2) in zip(poly, poly[1:] + poly[:1]):
                            if (v1 > v) != (v2 > v) and u < u1 + (v - v1) * (u2 - u1) / (v2 - v1):
                                c = not c
                        return c
                    # a turned hole that would cut the plate edge (circle not inside the outline) is left out
                    inside = lambda h: all(pin(h[0] + (h[2] + 0.4) * math.cos(t), h[1] + (h[2] + 0.4) * math.sin(t))
                                           for t in np.linspace(0, 2 * math.pi, 16, endpoint=False))
                    dropped = [h for j, h in enumerate(H) if j in done and not inside(h)]
                    H = [h for j, h in enumerate(H) if not (j in done and not inside(h))]
                    if dropped:
                        LOG.setdefault("horn_holes_dropped", []).append(dict(part=pn, holes=[tuple(round(c, 2) for c in h[:2]) for h in dropped]))
                    ss[i] = (x[0], (a[0], a[1], a[2], a[3], a[4], H), x[2])
    return n


def leg_lengths(links, joints, dz):
    """THIGH_EXTRA_MM / SHANK_EXTRA_MM: the thigh is stretched across v19 z 160 (between the hip pitch horn and the
    knee servo), the shank across v19 z 85 (between the knee horn and the ankle pitch servo); dz = layout A drop"""
    out = []
    for side in ("R", "L"):
        # (the shank cut also moves down with the thigh extension: v19 z 85 is then at 85 + dz - THIGH_EXTRA_MM)
        for T, link, zc, below in ((THIGH_EXTRA_MM, "thigh", 160.0 + dz, ("shank", "ankle_link", "foot")),
                                   (SHANK_EXTRA_MM, "shank", 85.0 + dz - THIGH_EXTRA_MM, ("ankle_link", "foot"))):
            if not T:
                continue
            L = links[f"{side}_{link}"]
            for pn, ss in L["parts"].items():
                L["parts"][pn] = [_stretch(x, zc, T) for x in ss]
            for k in below:
                _shift_link(links[f"{side}_{k}"], -T)
            names = {"thigh": ("knee", "ankle_pitch", "ankle_roll"), "shank": ("ankle_pitch", "ankle_roll")}[link]
            for j in joints:
                if j["name"] in [f"{side}_{n}" for n in names]:
                    p = j["point_mm"]; j["point_mm"] = (p[0], p[1], p[2] - T)
            out.append(dict(side=side, link=link, extra_mm=T, cut_z=zc))
    return out


def rename_servos(links, joints):
    out = []
    for ln, L in links.items():
        for pn in list(L["parts"]):
            if re.match(r"yaw_servo_[RL]_XC430$", pn) or re.match(r"arm_[RL]_servo_XC430$", pn):
                new = pn.replace("XC430", "XL430"); L["parts"][new] = L["parts"].pop(pn); out.append((pn, new))
    for j in joints:
        for key, kind in SERVO_KIND.items():
            if j["name"].endswith(key):
                j["actuator"] = kind + j["actuator"][len(j["actuator"].split(" ")[0]):] if " " in j["actuator"] else kind
    return out


def seats(links, frames, mp):
    """one-sided seats -> SEAT_GAP; enclosing faces below POCKET_MIN -> POCKET_MIN (per solid, case-side face moved)"""
    rows, _ = SF.scan(links, mp, per_solid=True)
    out = []
    by = {}
    for r in rows:
        by.setdefault((r["servo"], r["face"][:2]), []).append(r)
    for r in rows:
        if r["gap_mm"] > 0.5:
            continue
        opp = {"+x": "-x", "-x": "+x", "+y": "-y", "-y": "+y", "+z": "-z", "-z": "+z"}[r["face"][:2]]
        enclosed = any(q["gap_mm"] <= 0.5 for q in by.get((r["servo"], opp), []))
        target = POCKET_MIN if enclosed else SEAT_GAP
        if r["gap_mm"] >= target - 1e-6:
            continue
        fr = frames[r["servo"]]; Rm = np.c_[fr["X"], fr["Y"], fr["Z"]]
        ax = "xyz".index(r["face"][1]); sg = 1 if r["face"][0] == "+" else -1
        n_s = np.zeros(3); n_s[ax] = sg; nw = Rm @ n_s; k = int(np.argmax(np.abs(nw)))
        ss = links[r["link"]]["parts"][r["part"]]; s = ss[r["solid_index"]]
        if s[0] != "rprism" or IDX[s[1][0]] != k:
            out.append(dict(r, action="not handled")); continue
        d = target - max(r["gap_mm"], 0.0) + 0.025     # scan step margin
        axn, a0, a1, outer, inn, holes = s[1]
        p_s = np.zeros(3); p_s[ax] = {0: 14.25 * sg, 1: 11.25 if sg > 0 else -35.25, 2: 17.0 * sg}[ax]
        face_c = float((fr["O"] + Rm @ p_s)[k])
        if abs(a0 - face_c) <= abs(a1 - face_c):
            a0 += d * (1 if nw[k] > 0 else -1)
        else:
            a1 += d * (1 if nw[k] > 0 else -1)
        ss[r["solid_index"]] = ("rprism", (axn, min(a0, a1), max(a0, a1), outer, inn, holes), s[2])
        out.append(dict(r, action=f"{'pocket' if enclosed else 'seat'} gap {r['gap_mm']:.3f} -> {target}"))
    return out


def entry_relief(links, frames, mp, entries):
    """pocket walls: the 0.5 mm next to the entry edge is set back another 0.5 mm (stepped 0.5 x 0.5 chamfer).
    entries: {servo: world axis index and sign of the insertion side}"""
    rows, _ = SF.scan(links, mp, per_solid=True)
    out = []
    done = set()
    for r in rows:
        if r["gap_mm"] > 0.6 or r["servo"] not in entries:
            continue
        key = (r["link"], r["part"], r["solid_index"])
        if key in done:
            continue
        ss = links[r["link"]]["parts"][r["part"]]; s = ss[r["solid_index"]]
        if s[0] != "rprism":
            continue
        fr = frames[r["servo"]]; Rm = np.c_[fr["X"], fr["Y"], fr["Z"]]
        ax = "xyz".index(r["face"][1]); sg = 1 if r["face"][0] == "+" else -1
        n_s = np.zeros(3); n_s[ax] = sg; nw = Rm @ n_s; k = int(np.argmax(np.abs(nw)))
        if IDX[s[1][0]] != k:
            continue
        ek, esg = entries[r["servo"]]
        axn, a0, a1, outer, inn, holes = s[1]
        iu, iv = UVI[axn]
        if ek not in (iu, iv):
            continue
        coord = 0 if ek == iu else 1
        vals = [p[coord] for p in outer]
        end = max(vals) if esg > 0 else min(vals)
        # the case end on the entry side (world coordinate along ek)
        corners = [fr["O"] + Rm @ np.array([x, y, z]) for x in (-14.25, 14.25) for y in (-35.25, 11.25) for z in (-17, 17)]
        case_end = max(c[ek] for c in corners) if esg > 0 else min(c[ek] for c in corners)
        cut = end - esg * ENTRY_RELIEF
        def clip(loop, keep_side):
            P = [(p[0], p[1]) for p in loop]; rad = {(round(p[0], 6), round(p[1], 6)): p[2] for p in loop}
            a = [0.0, 0.0]; a[coord] = 1.0 if keep_side > 0 else -1.0
            c = cut if keep_side > 0 else -cut
            Q = B18._clip(P, a[0], a[1], c)
            return [(u, v, rad.get((round(u, 6), round(v, 6)), 0.0)) for u, v in Q]
        # main: the part away from the entry; strip: the 0.5 mm at the entry
        if esg > 0:
            main_loop = clip(outer, +1); strip_loop = clip(outer, -1)
        else:
            main_loop = clip(outer, -1); strip_loop = clip(outer, +1)
        strip_loop = [(u, v, 0.0) for u, v, _ in strip_loop]
        if len(main_loop) < 3 or len(strip_loop) < 3:
            continue
        main_loop = B18._fit_radii(main_loop)
        def area(L):
            return abs(sum(L[i][0] * L[(i + 1) % len(L)][1] - L[(i + 1) % len(L)][0] * L[i][1] for i in range(len(L)))) / 2 if len(L) > 2 else 0
        if area(strip_loop) < 0.1 or area(main_loop) < 1.0:
            continue
        p_s = np.zeros(3); p_s[ax] = {0: 14.25 * sg, 1: 11.25 if sg > 0 else -35.25, 2: 17.0 * sg}[ax]
        face_c = float((fr["O"] + Rm @ p_s)[k])
        b0, b1 = a0, a1
        if abs(a0 - face_c) <= abs(a1 - face_c):
            b0 += ENTRY_RELIEF * (1 if nw[k] > 0 else -1)
        else:
            b1 += ENTRY_RELIEF * (1 if nw[k] > 0 else -1)
        ss[r["solid_index"]] = ("rprism", (axn, a0, a1, main_loop, inn, holes), s[2])
        # the 0.5 mm strip carries no holes: copied holes lay outside its outline, and OCC read each such circle as a
        # loose cylinder solid that filled the case hole of the plate next to it (60 leg case holes closed in the STEP,
        # fixed 2026-11-28; the main solid keeps the holes)
        ss.append(("rprism", (axn, min(b0, b1), max(b0, b1), strip_loop, [], []), s[2]))
        done.add(key)
        out.append(dict(servo=r["servo"], part=r["part"], solid=r["solid_index"], entry_axis="xyz"[ek] + ("+" if esg > 0 else "-"), edge=round(end, 2)))
    return out


def press_fits(links):
    """coaxial purchased cylinder / printed hole and purchased bore / printed shaft pairs: measure, then +FIT_PLUS"""
    out = []
    buy = ("bearing", "shaft", "pin_4mm", "flap_pin", "axle", "6805", "684", "688")
    for ln, L in links.items():
        cyls = []
        for pn, ss in L["parts"].items():
            if not any(k in pn for k in buy) or "rocker_pin" in pn:
                continue
            for s in ss:
                if s[0] == "cyl":
                    c, a, r, h = s[1]; a = np.array(a, float) / np.linalg.norm(a); c = np.array(c, float)
                    k0 = int(np.argmax(np.abs(a)))
                    cyls.append((pn, "outer", c, np.abs(a), r, sorted((c[k0], c[k0] + a[k0] * h))))
                elif s[0] == "rprism":
                    ax = s[1][0]; k = IDX[ax]; iu, iv = UVI[ax]
                    us = [p[0] for p in s[1][3]]; vs = [p[1] for p in s[1][3]]
                    rr = (max(us) - min(us)) / 2
                    if abs((max(vs) - min(vs)) / 2 - rr) < 0.05:
                        c = np.zeros(3); c[iu] = (max(us) + min(us)) / 2; c[iv] = (max(vs) + min(vs)) / 2; c[k] = s[1][1]
                        a = np.zeros(3); a[k] = 1.0
                        cyls.append((pn, "outer", c, a, rr, (s[1][1], s[1][2])))
                        for hu, hv, hrr in s[1][5]:
                            c2 = np.zeros(3); c2[iu] = hu; c2[iv] = hv; c2[k] = s[1][1]
                            cyls.append((pn, "bore", c2, a, hrr, (s[1][1], s[1][2])))
        for pn_b, kind, c, a, rb, ext in cyls:
            k = int(np.argmax(np.abs(a))); axc = "xyz"[k]; iu, iv = UVI[axc]
            for pn, ss in L["parts"].items():
                if pn == pn_b or any(t in pn for t in buy):
                    continue
                for i, s in enumerate(ss):
                    if s[0] != "rprism" or s[1][0] != axc:
                        continue
                    axn, a0, a1, outer, inn, holes = s[1]
                    if min(a1, ext[1]) - max(a0, ext[0]) <= 0.05:       # no axial overlap
                        continue
                    if kind == "outer":
                        for j, (hu, hv, hrr) in enumerate(holes):
                            if math.hypot(hu - c[iu], hv - c[iv]) < 0.2 and abs(hrr - rb) < 0.4:
                                nh = list(holes); nh[j] = (hu, hv, hrr + FIT_PLUS)
                                ss[i] = ("rprism", (axn, a0, a1, outer, inn, nh), s[2])
                                out.append(dict(link=ln, purchased=pn_b, printed=pn, kind="hole for purchased part",
                                                radial_fit_mm=round(hrr - rb, 3), new_radial_fit_mm=round(hrr + FIT_PLUS - rb, 3)))
                    else:
                        us = [p[0] for p in outer]; vs = [p[1] for p in outer]
                        rr = (max(us) - min(us)) / 2
                        cu, cv = (max(us) + min(us)) / 2, (max(vs) + min(vs)) / 2
                        if abs((max(vs) - min(vs)) / 2 - rr) < 0.05 and math.hypot(cu - c[iu], cv - c[iv]) < 0.2 and abs(rr - rb) < 0.4:
                            out.append(dict(link=ln, purchased=pn_b, printed=pn, kind="printed shaft in purchased bore",
                                            radial_fit_mm=round(rb - rr, 3), new_radial_fit_mm=round(rb - rr, 3),
                                            note="already set (hub radius 12.4)" if "hip_yaw_bracket" in pn else ""))
    return out


BOSS_W = 2.5                # ring of material around a thin-wall case hole
BOSS_T = 2.0


def hole_bosses(links, warnings, frames):
    """v19 case holes with < 1.2 mm wall: a boss ring (hole r + 2.5) on the outer face of the outermost plate"""
    out = []
    seen = set()
    for w in warnings:
        key = (w["servo"], w["hole"])
        if key in seen:
            continue
        seen.add(key)
        fr = frames[w["servo"]]; p, n = X.HOLES[w["hole"] - 1]; pw, nw = X.to_world(fr, p, n)
        k = int(np.argmax(np.abs(nw))); axc = "xyz"[k]; iu, iv = UVI[axc]; sg = 1 if nw[k] > 0 else -1
        part = links[w["link"]]["parts"][w["part"]]
        r = B19.CASE_HOLE_D / 2
        ext = [x[1][2] if sg > 0 else x[1][1] for x in part if x[0] == "rprism" and x[1][0] == axc
               and any(abs(h[0] - pw[iu]) < 0.01 and abs(h[1] - pw[iv]) < 0.01 for h in x[1][5])]
        if not ext:
            continue
        # a boss on the outer face would run into the shell latch beam (frame front, y +-3.8 around the leg
        # centre), so the hole is left out instead: these servos keep 6 of their 8 side screws
        for i, x in enumerate(part):
            if x[0] == "rprism" and x[1][0] == axc:
                a = x[1]
                part[i] = (x[0], (a[0], a[1], a[2], a[3], a[4], [h for h in a[5] if not (abs(h[0] - pw[iu]) < 0.01 and abs(h[1] - pw[iv]) < 0.01)]), x[2])
        out.append(dict(servo=w["servo"], hole=w["hole"], part=w["part"], action="hole removed (wall 0.5 mm; boss would hit the shell latch)"))
    return out


def cable_clips(links):
    """open J-hooks on the back of the leg frames (cable 3.5 x 1.5 slides in past a 1.2 mm lip: printed snap)"""
    out = []
    for side in ("R", "L"):
        ys = -40.0 if side == "R" else 40.0
        # thigh clip at z 112-118 (under the V-cut back wall top, z 119 at the leg centre); shank clip at z 38-44: inside r 24 of the ankle pitch axis (ankle roll servo front face r 34, foot horn plate
        # r 27.4 never sweep it); y kept between the case screw heads at leg centre +-6
        for ln, pn, zc in ((f"{side}_thigh", f"{side}_thigh_frame", 115.0), (f"{side}_shank", f"{side}_shank_frame", 41.0)):
            part = links[ln]["parts"][pn]
            backs = [x for x in part if x[0] == "rprism" and x[1][0] == "x" and x[1][2] < 0
                     and min(q[1] for q in x[1][3]) <= zc - 3 and max(q[1] for q in x[1][3]) >= zc + 3]
            if not backs:
                out.append((ln, "no back wall at z", zc)); continue
            xb = min(x[1][1] for x in backs)          # outer face of the back wall
            rgb = part[0][2]
            z0, z1 = zc - 3.0, zc + 3.0
            part += [PROFI("z", z0, z1, rrect(xb - 3.5, xb, ys - 3.3, ys - 1.8, 0.3), [], rgb),          # post
                     PROFI("z", z0, z1, rrect(xb - 3.5, xb - 2.0, ys - 3.3, ys + 3.2, 0.3), [], rgb),     # bar (2.0 mm channel)
                     PROFI("z", z0, z1, rrect(xb - 2.0, xb - 1.2, ys + 2.4, ys + 3.2, 0.2), [], rgb)]     # lip (1.2 mm opening)
            out.append((ln, round(xb, 2), zc))
    return out


LATCH_X0 = 18.6            # beam / saddle-bar inner face of the shell latch (frame front face at 18.5: 0.1 gap)


def latch_gaps(links):
    """shell beam latch: beam + saddle bar inner face 18.6 -> 18.75 (0.25 to the frame face, barb tip stays at
    17.6 so the catch depth grows 0.15); frame pad y +-5 -> +-4.95 (0.25 to the saddle legs at +-5.2)"""
    out = []
    xn = 18.5 + SNAP_MIN
    for side in ("R", "L"):
        ys = -40.0 if side == "R" else 40.0
        for ln, sh, fr in ((f"{side}_thigh", f"{side}_thigh_shell", f"{side}_thigh_frame"), (f"{side}_shank", f"{side}_shank_shell", f"{side}_shank_frame")):
            P = links[ln]["parts"]
            n = 0
            for i, x in enumerate(P[sh]):
                if x[0] != "rprism" or x[1][0] not in "zy":
                    continue
                a = x[1]; k = 0 if a[0] == "z" else 1          # index of the x coordinate in the outline
                if not any(abs(q[k] - LATCH_X0) < 1e-6 for q in a[3]):
                    continue
                d = xn - LATCH_X0
                o = [tuple((c + d if (j == k and (abs(c - LATCH_X0) < 1e-6 or abs(c - 19.8) < 1e-6)) else c) for j, c in enumerate(q)) for q in a[3]]
                P[sh][i] = (x[0], (a[0], a[1], a[2], o, a[4], a[5]), x[2]); n += 1
            m = 0
            for i, x in enumerate(P[fr]):
                a = x[1]
                if x[0] == "rprism" and a[0] == "z" and sorted({round(q[0], 3) for q in a[3]}) == [18.5, 21.5]:
                    vs = sorted({round(q[1], 3) for q in a[3]})
                    if len(vs) == 2 and abs(vs[1] - vs[0] - 10.0) < 1e-6:
                        o = [(q[0], ys + (4.95 if q[1] > ys else -4.95)) + tuple(q[2:]) for q in a[3]]
                        P[fr][i] = (x[0], (a[0], a[1], a[2], o, a[4], a[5]), x[2]); m += 1
            out.append(dict(link=ln, beam_solids=n, pads=m, beam_gap=(0.1, round(xn - 18.5, 2)), pad_gap=(0.2, 0.25)))
    return out


def narrow_latch(links):
    """v19 knee / ankle pitch case holes 1,2 (11,12) sat 0.65 mm from the latch groove (groove y +-4 around the leg
    centre, holes at +-6): groove -> +-2.6, beam + barb -> +-2.4, so the holes keep ~2 mm of wall (holes stay)"""
    out = []
    for side in ("R", "L"):
        ys = -40.0 if side == "R" else 40.0
        for ln, sh, fr in ((f"{side}_thigh", f"{side}_thigh_shell", f"{side}_thigh_frame"), (f"{side}_shank", f"{side}_shank_shell", f"{side}_shank_frame")):
            P = links[ln]["parts"]
            ng = 0
            for i, x in enumerate(P[fr]):
                a = x[1]
                if x[0] != "rprism" or a[0] != "x" or not a[4]:
                    continue
                inn = []
                for loop in a[4]:
                    us = sorted({round(q[0] - ys, 3) for q in loop})
                    if us == [-4.0, 4.0]:
                        loop = [(ys + (2.6 if q[0] > ys else -2.6),) + tuple(q[1:]) for q in loop]; ng += 1
                    inn.append(loop)
                P[fr][i] = (x[0], (a[0], a[1], a[2], a[3], inn, a[5]), x[2])
            nb = 0
            for i, x in enumerate(P[sh]):
                a = x[1]
                if x[0] != "rprism":
                    continue
                if a[0] == "z":
                    vs = sorted({round(q[1] - ys, 3) for q in a[3]})
                    if vs == [-3.8, 3.8]:
                        o = [(q[0], ys + (2.4 if q[1] > ys else -2.4)) + tuple(q[2:]) for q in a[3]]
                        P[sh][i] = (x[0], (a[0], a[1], a[2], o, a[4], a[5]), x[2]); nb += 1
                elif a[0] == "y" and abs(a[1] - (ys - 3.8)) < 1e-6 and abs(a[2] - (ys + 3.8)) < 1e-6:
                    P[sh][i] = (x[0], (a[0], ys - 2.4, ys + 2.4, a[3], a[4], a[5]), x[2]); nb += 1
            out.append(dict(link=ln, grooves=ng, beam_solids=nb))
    return out


def thin_wall_after(links, frames):
    """wall left around the v19 thin-wall holes after the latch change"""
    out = []
    for w in B19.LOG.get("wall_warnings", []):
        fr = frames[w["servo"]]; p, n = X.HOLES[w["hole"] - 1]; pw, nw = X.to_world(fr, p, n)
        part = links[w["link"]]["parts"][w["part"]]
        k = int(np.argmax(np.abs(nw))); axc = "xyz"[k]; iu, iv = UVI[axc]
        for x in part:
            if x[0] == "rprism" and x[1][0] == axc and any(abs(h[0] - pw[iu]) < 0.01 and abs(h[1] - pw[iv]) < 0.01 for h in x[1][5]) \
                    and abs(x[1][2] - 18.5) < 1e-6:
                a = x[1]
                me = (x[0], (a[0], a[1], a[2], a[3], a[4], [h for h in a[5] if not (abs(h[0] - pw[iu]) < 0.01 and abs(h[1] - pw[iv]) < 0.01)]), x[2])
                ws = [B19._wall_left([y if y is not x else me for y in part], me, (pw[iu], pw[iv]), B19.CASE_HOLE_D / 2)]
                out.append(dict(servo=w["servo"], hole=w["hole"], solid_x=(a[1], a[2]), wall_after=min(ws)))
    return out


def _cut(sol, n, c):
    """keep n . p <= c (world, n 3-vector) of an rprism; exact in the profile plane, conservative across the thickness"""
    if sol[0] != "rprism":
        return sol
    axn, a0, a1, outer, inn, holes = sol[1]
    k, (iu, iv) = IDX[axn], UVI[axn]
    cc = c - max(n[k] * a0, n[k] * a1)
    rad = {(round(q[0], 6), round(q[1], 6)): q[2] for q in outer}
    Q = B18._clip([(q[0], q[1]) for q in outer], n[iu], n[iv], cc)
    if len(Q) < 3:
        return None
    loop = B18._fit_radii([(u, v, rad.get((round(u, 6), round(v, 6)), 0.0)) for u, v in Q])
    inn2 = [l for l in inn if all(n[iu] * q[0] + n[iv] * q[1] <= cc - 1.2 for q in l)]
    holes2 = [h for h in holes if n[iu] * h[0] + n[iv] * h[1] + h[2] * math.hypot(n[iu], n[iv]) <= cc - 1.2]
    return ("rprism", (axn, a0, a1, loop, inn2, holes2), sol[2])


def _cut_part(ss, n, c, sel=lambda x: True):
    out, nc = [], 0
    for x in ss:
        if x[0] == "rprism" and sel(x):
            y = _cut(x, n, c)
            if y is not None:
                out.append(y)
            nc += 1
        else:
            out.append(x)
    ss[:] = out
    return nc


def _split_mid(ss, sel, coord, lo, hi, n, c):
    """solids picked by sel: the band lo..hi of profile coordinate `coord` (0 = u, 1 = v) is cut by n . p <= c,
    the rest of the solid stays whole"""
    out, nc = [], 0
    for x in ss:
        if x[0] != "rprism" or not sel(x):
            out.append(x); continue
        m = [0.0, 0.0, 0.0]; m[UVI[x[1][0]][coord]] = 1.0
        neg = [-v for v in m]
        left = _cut(x, m, lo)                                      # coord <= lo
        right = _cut(x, neg, -hi)                                  # coord >= hi
        mid = _cut(x, neg, -lo)                                    # lo <= coord <= hi, then the cut
        mid = _cut(mid, m, hi) if mid is not None else None
        mid = _cut(mid, n, c) if mid is not None else None
        out += [y for y in (left, right, mid) if y is not None]
        nc += 1
    ss[:] = out
    return nc


def _thigh_back_B(links, side, ys):
    """layout B only: thigh back wall cut under the lying roll servo (+ ties)"""
    P = lambda ln, pn: links[ln]["parts"][pn]
    # hip pitch + (thigh back wall top met the roll servo / bracket): back wall middle (roll servo, bracket side
    # plates and hip cover y-span, +-21 around the leg centre) cut down; outer 3.7 mm strips stay full height
    back = lambda x: x[1][0] == "x" and x[1][2] <= -14.0 and max(q[1] for q in x[1][3]) > 130.0
    # V-shaped top z <= 119 + |y - c| (45 deg both ways: prints upside down without support)
    n1 = _split_mid(P(f"{side}_thigh", f"{side}_thigh_frame"), back, 0, ys, ys + 21.0, (0, -1, 1), 119.0 - ys)
    n1 += _split_mid(P(f"{side}_thigh", f"{side}_thigh_frame"), back, 0, ys - 21.0, ys, (0, 1, 1), 119.0 + ys)
    # inner half: the wall above the knee-pocket notch would be an island, so also z <= 130 there
    lo_i, hi_i = (ys, ys + 21.0) if side == "R" else (ys - 21.0, ys)
    n1 += _split_mid(P(f"{side}_thigh", f"{side}_thigh_frame"), back, 0, lo_i, hi_i, (0, 0, 1), 130.0)
    # ties so nothing is left floating (printcheck pieces):
    tf = P(f"{side}_thigh", f"{side}_thigh_frame"); rgb_t = tf[0][2]
    for g in (-1, 1):       # thigh: outer strips down to z 126 + bridge into the lower back wall (|y - c| <= 17)
        tf += [PROFI("x", -18.5, -14.65, rrect(*sorted((ys + g * 20.9, ys + g * 24.7)), 126.0, 146.0, 0.0), [], rgb_t),
               PROFI("x", -18.5, -14.65, [(ys + g * 16.9, 126.0, 0), (ys + g * 21.0, 126.0, 0), (ys + g * 21.0, 140.0, 0),
                                          (ys + g * 16.9, 135.9, 0)][::g], [], rgb_t)]
    return n1


def _cover_B(links, side, ys):
    """layout B only: hip cover / bracket side plate chamfers"""
    P = lambda ln, pn: links[ln]["parts"][pn]
    # knee + at hip 0 (heel met the hip cover / bracket bottom-back): 45 deg chamfer x + z <= 97 (cover) / 99 (plates)
    cov = P(f"{side}_hip_yaw_link", f"{side}_hip_cover")
    n5 = _cut_part(cov, (-1.0, 0.0, -1.0), -97.0)          # keep x + z >= 97
    # hip pitch + (knee servo top met the cover's front-bottom edge): keep z - x >= 183 (45 deg, from x -37 at z 146)
    n5 += _cut_part(cov, (1.0, 0.0, -1.0), -183.0)
    br = P(f"{side}_hip_yaw_link", f"{side}_hip_yaw_bracket")
    n6 = _cut_part(br, (-1.0, 0.0, -1.0), -99.0, lambda x: x[1][0] == "y")
    return n5, n6


def widen_ranges(links):
    """trim the parts that first stopped a joint (sim/walk/ranges v20pre single-joint contacts)"""
    log = []
    for side in ("R", "L"):
        s = -1 if side == "R" else 1
        ys = 40.0 * s
        P = lambda ln, pn: links[ln]["parts"][pn]
        n1 = n5 = n6 = 0
        if LAYOUT == "B":
            n1 = _thigh_back_B(links, side, ys)
        # ankle pitch + (shank back wall top met the ankle roll servo): back wall above z 60 cut to z 64 in the middle
        sback = lambda x: x[1][0] == "x" and x[1][2] <= -14.0 and min(q[1] for q in x[1][3]) >= 59.9
        # (whole width: the outer strips met the ankle bracket plates; the side plates stay tied through the front walls)
        n2 = _split_mid(P(f"{side}_shank", f"{side}_shank_frame"), sback, 0, ys - 25.0, ys + 25.0, (0, 0, 1), 64.0)
        # ... and its ends trimmed to the lower wall's width (|y - leg centre| <= 22; the bracket plates start at 23)
        sh = P(f"{side}_shank", f"{side}_shank_frame")
        n2 += _cut_part(sh, (0.0, 1.0, 0.0), ys + 22.0, sback) + _cut_part(sh, (0.0, -1.0, 0.0), -(ys - 22.0), sback)
        # hip yaw (the two ankle brackets meet): inner-back vertical corner chamfered 8 x 8 (inner = toward y 0)
        yi = ys - s * 27.0                              # bracket inner face (R: -13); n = (-1, -s, 0)
        # (back plate only: cutting the inner side plate end left a 90 mm2 overhang in the +x print)
        n3 = _cut_part(P(f"{side}_ankle_link", f"{side}_ankle_bracket"), (-1.0, -s * 1.0, 0.0), 72.0 - s * yi - 8.0,
                       lambda x: x[1][0] == "x")
        # ankle roll (foot top rim met the bracket bottom): rim z 16-28 -> 16-22
        sole = P(f"{side}_foot", f"{side}_foot_sole")
        n4 = 0
        for i, x in enumerate(sole):
            a = x[1]
            if x[0] == "rprism" and a[0] == "z" and abs(a[1] - 16.0) < 1e-6 and abs(a[2] - 28.0) < 1e-6:
                sole[i] = (x[0], (a[0], a[1], 22.0, a[3], a[4], a[5]), x[2]); n4 += 1
        # ... and the horn base block (z 12-18, y +-21) whose top edges met the bracket plates: y +-16 (stays inside r 23
        # of the roll axis; the bracket plates start at r 24.3)
        blk = lambda x: x[1][0] == "z" and abs(x[1][1] - 12.0) < 1e-6 and abs(x[1][2] - 18.0) < 1e-6
        n4 += _cut_part(sole, (0.0, 1.0, 0.0), ys + 16.0, blk) + _cut_part(sole, (0.0, -1.0, 0.0), -(ys - 16.0), blk)
        if LAYOUT == "B":
            n5, n6 = _cover_B(links, side, ys)
        rgb_s = sh[0][2]
        for g in (-1, 1):       # shank: posts from the trimmed back wall up into the side plates (clear of the bracket plates)
            sh.append(PROFI("x", -18.5, -14.65, rrect(*sorted((ys + g * 18.0, ys + g * 22.5)), 60.0, 78.0, 0.0), [], rgb_s))
        # ankle bracket: the 0.3 seat moved the back plate off the side plates; strips outside the servo outline rejoin it
        ab = P(f"{side}_ankle_link", f"{side}_ankle_bracket"); rgb_a = ab[0][2]
        for y0, y1 in ((ys + s * 27.0, ys + s * 14.75), (ys - s * 14.75, ys - s * 19.0)):      # outer, inner
            ab.append(PROFI("x", -68.4, -67.9, rrect(*sorted((y0, y1)), 27.0, 50.0, 0.0), [], rgb_a))
        # inward hip roll (the two sole slabs met at their inner edges, x -27.5, 7.7 above the floor): the sole moves
        # outward by FOOT_OUT_MM with its pads; the horn plate and its base block stay on the ankle roll horn
        nf = 0
        if FOOT_OUT_MM:
            keep = lambda x: x[0] == "rprism" and ((x[1][0] == "x" and abs(x[1][1] + 29.9) < 0.05) or
                                                   (x[1][0] == "z" and abs(x[1][1] - 12.0) < 1e-6 and abs(x[1][2] - 18.0) < 1e-6))
            dy = s * FOOT_OUT_MM                         # R: -y, L: +y
            # the foot top rim (z 16-22, decoration) would come under the ankle bracket's inner plate: dropped
            rim = lambda x: x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - 16.0) < 1e-6 and abs(x[1][2] - 22.0) < 1e-6
            sole[:] = [x if keep(x) else build4.to_local(x, (0.0, -dy, 0.0)) for x in sole if not rim(x)]
            nf = sum(1 for x in sole if not keep(x))
        # ... then the shank shells' inner walls met (y 9.5 from the centre line): inner wall dropped, the shell ends
        # 27 from the leg centre on the inner side (frame inner plate at 24.7, ankle bracket at 27)
        ssh = P(f"{side}_shank", f"{side}_shank_shell")
        n7 = _cut_part(ssh, (0.0, -s * 1.0, 0.0), -s * (ys - s * SHANK_SHELL_IN))
        log.append(dict(side=side, thigh_back=n1, shank_back=n2, ankle_bracket=n3, foot_rim=n4, cover=n5, side_plates=n6, foot_out=nf, shank_shell_in=n7))
    return log


# ---------------------------------------------------------------- XL430 horn / idler fit (first print, owner 2026-11-27)
# ROBOTIS STEP (XL-430_new.stp; XC-430_idle.stp is the same here): the horn disc face is at z_s 19.0 and only a centre
# hub r 4.0 rises to 20.9; the idler face is at -19.0 with a cap r 5.3 out to -20.0.  Up to v20 the horn was a full
# r 10.25 disc to 20.9, so the plates sat on the hub with 1.9-2.2 mm of air under the screw ring.
SERVO_STEP_XL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "references", "XL-430_new.stp")
HORN_FACE = 19.0            # |z_s| of the horn disc face and of the idler face
HUB_R, CAP_R = 4.0, 5.3
HUB_CLR, CAP_CLR = 0.5, 0.35   # centre hole clearance per side (>= POCKET_MIN)
PAD_R = 10.25               # pad on the plate's servo side, down to the horn / idler face (inside the old horn disc)
HORN_SCREW = 5.0            # M2 x 5 (owner's screws)
UNDER_HEAD = 2.0            # plate left under the screw head -> 3.0 mm in the horn tap
UNDER_HEAD_RANGE = (1.6, 2.4)   # snap the counterbore floor to a solid face in this range (tap depth 3.5, >= 2.6 thread)
HORN_TAP = 3.5              # M2 tap depth from the horn / idler face (blind, bottom at |z_s| 15.5)
CB_D = 4.4                  # counterbore for the M2 pan head (3.8-4.0)


def _inside_loop(sol, u, v, r):
    from matplotlib.path import Path
    loop = np.asarray(build4.sampled(sol)[1][3])[:, :2]
    t = np.linspace(0, 2 * math.pi, 24, endpoint=False)
    return bool(Path(loop).contains_points(np.c_[u + r * np.cos(t), v + r * np.sin(t)]).all())


def xl_horn_fit(links):
    """horn / idler model -> XL shape; every printed plate on a horn (centre hole or 4 screws) or on an idler with
    4 screws gets a pad down to the true face, a centre hole clear of the hub / cap, and M2 x 5 counterbores"""
    log = dict(model=0, plates=[], screws=[])
    for ln, L in links.items():
        for pn, ss in L["parts"].items():
            if "adapter" in pn or not re.search(r"(_horn|_idler)(_X[CML]430)?$", pn) or not all(s[0] == "cyl" for s in ss):
                continue
            new = []
            for s in ss:
                c, a, r, h = s[1]
                if abs(r - 10.25) > 1e-6 or len(ss) > 1:
                    new.append(s); continue
                horn = abs(h - 3.9) < 1e-6
                new += [("cyl", (c, a, 10.25, HORN_FACE - 17.0), s[2]),
                        ("cyl", (c, a, HUB_R if horn else CAP_R, (20.9 if horn else 20.0) - 17.0), s[2])]
                log["model"] += 1
            ss[:] = new
    frames = X.servo_frames(links)
    for sv, fr in sorted(frames.items()):
        Z = np.asarray(fr["Z"], float); k = int(np.argmax(np.abs(Z))); axc = "xyz"[k]; iu, iv = UVI[axc]
        O = np.asarray(fr["O"], float); sg = float(Z[k]); cu, cv = O[iu], O[iv]
        for side, sd, face_m, r_ctr in (("horn", 1, 20.9, HUB_R + HUB_CLR), ("idler", -1, 20.0, CAP_R + CAP_CLR)):
            n_of = lambda w: (w - O[k]) * sg * sd               # distance from the case centre plane, outward on this side
            w_of = lambda n: O[k] + sg * sd * n
            for ln, L in links.items():
                for pn, ss in L["parts"].items():
                    if "servo" in pn or "adapter" in pn or re.search(r"(_horn|_idler)(_X[CML]430)?$", pn):
                        continue
                    for i in range(len(ss)):
                        s = ss[i]
                        if s[0] != "rprism" or s[1][0] != axc:
                            continue
                        axn, a0, a1, outer, inn, holes = s[1]
                        n0, n1 = sorted((n_of(a0), n_of(a1)))
                        if not (face_m - 0.05 <= n0 <= face_m + 0.6):
                            continue
                        ctr = [h for h in holes if math.hypot(h[0] - cu, h[1] - cv) < 0.05]
                        ring = [h for h in holes if abs(math.hypot(h[0] - cu, h[1] - cv) - 8.0) < 0.1 and h[2] < 1.5]
                        if (side == "horn" and not (ctr or ring)) or (side == "idler" and len(ring) < 3):
                            continue
                        # pad + centre hole
                        holes2 = [(h[0], h[1], max(h[2], r_ctr)) if h in ctr else h for h in holes]
                        ss[i] = ("rprism", (axn, a0, a1, outer, inn, holes2), s[2])
                        # (0.5 into the plate: touching solids read as separate pieces in the 1 mm voxel check)
                        pad = PROFI(axc, w_of(HORN_FACE), w_of(n0 + 0.5), _ring(cu, cv, PAD_R), [], s[2],
                                    [(cu, cv, r_ctr)] + [(h[0], h[1], h[2]) for h in ring])
                        ss.append(pad)
                        rec = dict(servo=sv, side=side, link=ln, part=pn, solid=i, plate_mm=round(n1 - n0, 2),
                                   pad_mm=round(n0 - HORN_FACE, 2), centre_d_before=[round(2 * h[2], 2) for h in ctr],
                                   centre_d=round(2 * r_ctr, 2), screws=len(ring))
                        # counterbores: floor snapped to a face of the plate / pad in UNDER_HEAD_RANGE, else UNDER_HEAD
                        faces = [n0, n1] + [n_of(x[1][1]) for x in ss if x[0] == "rprism" and x[1][0] == axc] + \
                                [n_of(x[1][2]) for x in ss if x[0] == "rprism" and x[1][0] == axc]
                        lo, hi = HORN_FACE + UNDER_HEAD_RANGE[0], HORN_FACE + UNDER_HEAD_RANGE[1]
                        cand = [f for f in faces if lo - 1e-6 <= f <= hi + 1e-6]
                        n_cb = min(cand, key=lambda f: abs(f - HORN_FACE - UNDER_HEAD)) if cand else HORN_FACE + UNDER_HEAD
                        rec["under_head_mm"] = round(n_cb - HORN_FACE, 2)
                        rec["thread_mm"] = round(HORN_SCREW - (n_cb - HORN_FACE), 2)
                        cb_done = []
                        for h in ring:
                            u, v = h[0], h[1]
                            hit = lambda x: x[0] == "rprism" and x[1][0] == axc and any(abs(g[0] - u) < 0.05 and abs(g[1] - v) < 0.05 for g in x[1][5])
                            chain = sorted([j for j, x in enumerate(ss) if hit(x)], key=lambda j: min(n_of(ss[j][1][1]), n_of(ss[j][1][2])))
                            cur = HORN_FACE
                            used = []
                            for j in chain:
                                m0, m1 = sorted((n_of(ss[j][1][1]), n_of(ss[j][1][2])))
                                if m0 > cur + 0.05:
                                    break
                                cur = max(cur, m1); used.append(j)
                            # blocked: material of this part without the hole right behind the chain
                            P = np.zeros(3); P[iu], P[iv] = u, v
                            blocked = []
                            for j, x in enumerate(ss):
                                if j in used or x[0] != "rprism" or hit(x):
                                    continue
                                m0, m1 = sorted((n_of(x[1][1]), n_of(x[1][2])))
                                if m1 <= cur - 0.05 or m0 > cur + 30.0:
                                    continue
                                P[k] = w_of(max(m0, cur) + 0.05)
                                if geom4.inside(x, P[None])[0]:
                                    blocked.append(j)
                            srec = dict(servo=sv, side=side, part=pn, uv=(round(u, 2), round(v, 2)), grip_mm=round(cur - HORN_FACE, 2))
                            if blocked:
                                srec["note"] = "no screw here (hole covered by the next plate)"
                                log["screws"].append(srec); continue
                            for j in used:
                                x = ss[j]; m0, m1 = sorted((n_of(x[1][1]), n_of(x[1][2])))
                                if m1 <= n_cb + 0.01:
                                    continue
                                cb_done.append((j, u, v))
                            srec["counterbore_depth_mm"] = round(cur - n_cb, 2)
                            log["screws"].append(srec)
                        # apply: split solids that straddle the floor, widen the screw holes beyond it
                        by = {}
                        for j, u, v in cb_done:
                            by.setdefault(j, []).append((u, v))
                        new_solids = {}
                        for j, uvs in by.items():
                            x = ss[j]; axn, b0, b1, ou, il, hl = x[1]
                            wide = [(g[0], g[1], CB_D / 2) if any(abs(g[0] - u) < 0.05 and abs(g[1] - v) < 0.05 for u, v in uvs) and g[2] < CB_D / 2 else g for g in hl]
                            # centre hole beyond the floor: back to its old size where it would leave < MIN_WALL to the
                            # counterbores (idler cap r 5.65 vs bores at r 8 - 2.2; the cap ends at the plate's near face)
                            if ctr and r_ctr + MIN_WALL > 8.0 - CB_D / 2:
                                wide = [(g[0], g[1], min(h[2] for h in ctr)) if math.hypot(g[0] - cu, g[1] - cv) < 0.05 else g for g in wide]
                            m0, m1 = sorted((n_of(b0), n_of(b1)))
                            for u, v in uvs:
                                if not _inside_loop(x, u, v, CB_D / 2 + 0.4):
                                    rec.setdefault("counterbore_near_edge", []).append((round(u, 2), round(v, 2)))
                            if m0 >= n_cb - 0.01:
                                new_solids[j] = [("rprism", (axn, b0, b1, ou, il, wide), x[2])]
                            else:
                                wc = w_of(n_cb)
                                inner = sorted((w_of(m0), wc)); outer_ = sorted((wc, w_of(m1)))
                                new_solids[j] = [("rprism", (axn, inner[0], inner[1], ou, il, hl), x[2]),
                                                 ("rprism", (axn, outer_[0], outer_[1], ou, il, wide), x[2])]
                        if new_solids:
                            ss[:] = [y for j, x in enumerate(ss) for y in new_solids.get(j, [x])]
                        log["plates"].append(rec)
    return log


def ankle_back_reinforce(links, frames):
    """ankle bracket back (owner 2026-11-27: the round cut for the roll servo idler looked weak):
    * the idler cut in the back plate becomes a pocket: r 10.6 (idler disc r 10.25 + 0.35) as deep as the disc
      (+0.3), then r 5.65 for the cap (+0.3), then a closed floor; the back plate grows 1.5 mm backward behind the
      pocket only (y within 16 of the leg centre, the inner-back corner that meets the other leg stays where it was)
    * ties between the back plate and both side plates, outside the servo case (0.35) and below its cable slots, so
      the side plates no longer hang on the 8 mm spacer blocks across the 0.3 seat gap; the inner tie keeps to the
      45 deg corner cut of v20 and to the servo side of the inner plate"""
    out = []
    for side in ("R", "L"):
        s = -1 if side == "R" else 1
        fr = frames[f"{side}_ankle_roll_servo_XM430"]
        O = np.asarray(fr["O"], float); ys, zc = O[1], O[2]
        ab = links[f"{side}_ankle_link"]["parts"][f"{side}_ankle_bracket"]
        rgb = ab[0][2]
        xb = O[0] - 17.0 - SEAT_GAP                     # back plate front face (case idler face + 0.3)
        k = next(i for i, x in enumerate(ab) if x[0] == "rprism" and x[1][0] == "x" and abs(x[1][2] - xb) < 0.05 and len(x[1][3]) > 8)
        axn, a0, a1, outer, inn, holes = ab[k][1]
        r_old = max(math.hypot(q[0] - ys, q[1] - zc) for q in outer if abs(math.hypot(q[0] - ys, q[1] - zc) - 11.25) < 0.05)
        zbot = min(q[1] for q in outer); ztop = max(q[1] for q in outer)
        u_lo, u_hi = min(q[0] for q in outer), max(q[0] for q in outer)
        r_disc = 10.25 + POCKET_MIN
        def notch(q):
            d = math.hypot(q[0] - ys, q[1] - zc)
            if abs(d - r_old) > 0.05:
                return q
            if abs(q[1] - zbot) < 1e-6:
                return (ys + math.copysign(math.sqrt(r_disc ** 2 - (zbot - zc) ** 2), q[0] - ys), q[1], q[2])
            return (ys + (q[0] - ys) * r_disc / d, zc + (q[1] - zc) * r_disc / d, q[2])
        x_disc = O[0] - HORN_FACE - SEAT_GAP           # behind the idler disc face (z_s -19)
        x_cap = O[0] - 20.0 - SEAT_GAP                  # behind the cap (z_s -20)
        full = rrect(u_lo, u_hi, zbot, ztop, 0.0)
        ab[k] = PROFI("x", x_disc - 0.05, a1, [notch(q) for q in outer], inn, rgb, holes)       # layers overlap 0.05
        ab.append(PROFI("x", x_cap, x_disc, full, [], rgb, holes + [(ys, zc, CAP_R + POCKET_MIN)]))
        ab.append(PROFI("x", a0, x_cap + 0.05, full, [], rgb, holes))
        ab.append(PROFI("x", a0 - 1.5, a0 + 0.05, rrect(ys - 16.0, ys + 16.0, zbot, ztop, 2.0), [], rgb))
        # outer back corner down to the bed too (owner 2026-12-07: the 1.5 mm gap under it, 11 x 23 mm, got supports):
        # from 13.95 (over the r 2 corners of the extension) to the outer face, square, meets the outer plate's bed band
        yo0, yo1 = sorted((ys + s * 13.95, ys + s * 27.0))
        ab.append(PROFI("x", a0 - 1.5, a0 + 0.05, rrect(yo0, yo1, zbot, ztop, 0.0), [], rgb))
        # ties (z prisms, full plate height): outer between the back plate and the outer side plate (spacer zone)
        y_case_o, y_case_i = ys + s * (14.25 + POCKET_MIN), ys - s * (14.25 + POCKET_MIN)
        y_plate_o, y_plate_i = ys + s * 23.0, ys - s * 23.0       # servo-side faces of the side plates
        x_end = O[0] - 9.0                                          # ends 1.65 before the case screw hole at x_s -6
        # the case cable slots (both sides, z_s -17..-10.9, y_s -19.5..-8.7) open into this gap: ties stay below them
        Yv = np.asarray(fr["Y"], float)
        z_slot = min(O[2] + Yv[2] * -8.7, O[2] + Yv[2] * -19.5)
        ztie = min(ztop, z_slot - POCKET_MIN)
        ab.append(PROFI("z", zbot, ztie, [(a0, y_plate_o, 0.0), (x_end, y_plate_o, 0.0), (x_end, y_case_o, 0.0), (a0, y_case_o, 0.0)], [], rgb))
        # inner: inside the 45 deg inner-back corner cut of widen_ranges (meets the back face 8 mm in from the inner face)
        yi_face = ys - s * 27.0
        x_back = a0
        y_cut_at_back = yi_face + s * 8.0
        x_at_plate = x_back + abs(y_plate_i - y_cut_at_back)        # 45 deg
        poly = [(x_back, y_case_i, 0.0), (x_back, y_cut_at_back, 0.0), (x_at_plate, y_plate_i, 0.0), (x_end, y_plate_i, 0.0), (x_end, y_case_i, 0.0)]
        ab.append(PROFI("z", zbot, ztie, poly, [], rgb))
        out.append(dict(side=side, notch_r=(round(r_old, 2), r_disc), pocket_x=(round(a0, 2), round(x_cap, 2), round(x_disc, 2), round(a1, 2)),
                        back_extra_x=(round(a0 - 1.5, 2), round(a0, 2)), tie_x_end=round(x_end, 2), tie_z=(round(zbot, 2), round(ztie, 2)), inner_cut=(round(y_cut_at_back, 2), round(x_at_plate, 2))))
    return out


# ---------------------------------------------------------------- FDM joints (owner 2026-11-27: thin bands break)
# The thigh / shank side plates (horn ends) met the servo clamp walls only on face contacts: thigh 4 x 13.5 mm2
# (side plate bottom on the 3.85 strip, the strip's top corners even rounded r 2), shank 2 x 13.5 mm2 at the front
# + 2 x 1.3 x 3.85 at the back posts, all on a layer plane of the print (z).  Ranges were checked by a static sweep
# (new solids vs the neighbour links, margin 0.3; scratch sweep 2026-11-27): numbers in the comments below
# (knee flex is the negative rotation about +y there: the thigh box first meets the shank at -118 like the old frame).
THIGH_BOX_TOP = -40.87             # thigh box top relative to the hip pitch axis (z 104 at axis 144.87)
FIL = 3.0                           # inner fillet legs (45 deg triangles), >= 2 mm radius equivalent


def _tri(p, du, dv):
    """45 deg corner gusset loop at corner p = (u, v) with legs du, dv (signs give the direction)"""
    u, v = p
    return [(u, v, 0.0), (u + du, v, 0.0), (u, v + dv, 0.0)]


def fdm_joints(links, joints):
    J = {j["name"]: j for j in joints}
    out = []
    for side in ("R", "L"):
        ys = -40.0 if side == "R" else 40.0
        zh = J[f"{side}_hip_pitch"]["point_mm"][2]; zk = J[f"{side}_knee"]["point_mm"][2]; za = J[f"{side}_ankle_pitch"]["point_mm"][2]
        # ---- thigh: front + back walls across the whole width (side plate to side plate) from the strip bottom up to
        # z_hip - 40.9 (hip pitch servo corners sweep r 38.0 about the hip axis; wall corner x 14.65 at r 43.4) -> closed
        # box 37 x 49.4 (wall 3.5 / 3.85) over 18 mm.  Sweep: hip pitch -120..+120 free.
        tf = links[f"{side}_thigh"]["parts"][f"{side}_thigh_frame"]; rgb = tf[0][2]
        strip = [x for x in tf if x[0] == "rprism" and x[1][0] == "x" and abs(min(q[0] for q in x[1][3]) - (ys - 24.7)) < 0.01
                 and abs(max(q[0] for q in x[1][3]) - (ys + 24.7)) < 0.01]
        z0 = min(q[1] for x in strip for q in x[1][3]); zs = max(q[1] for x in strip for q in x[1][3])   # 80.37, 85.87
        zt = zh + THIGH_BOX_TOP
        n0 = len(tf)
        for xa, xb in ((14.65, 18.5), (-18.5, -14.65)):
            tf.append(PROFI("x", xa, xb, rrect(ys - 24.7, ys + 24.7, z0, zt, 0.0), [], rgb))
            # step gussets under the strip ends (wall 34 wide -> strip 49.4 wide): 4 x 4, inside r 26+ of the knee axis
            for g in (-1, 1):
                tf.append(PROFI("x", xa, xb, _tri((ys + g * 17.0, z0 + 0.5), g * 4.0, -4.5), [], rgb))
            # inner fillets of the box corners (x 14.65, side plate inner faces at |y - ys| 21.2), above the knee servo
            sx = 1 if xa > 0 else -1
            for g in (-1, 1):
                tf.append(PROFI("z", zs, zt, _tri((sx * 14.65, ys + g * 21.2), -sx * FIL, -g * FIL), [], rgb))
        out.append(dict(part=f"{side}_thigh_frame", box_z=(round(z0, 2), round(zt, 2)), solids=len(tf) - n0))
        # ---- shank: front wall across the whole width from 2 mm below the side plate bottom up to 14 above it (the
        # shell barb groove in the old wall stays below); back bar across the whole width z +8..+18 above the knee
        # cut-outs; back posts up to the bar (|y - ys| 18..22.5, outside it the ankle bracket plates pass).
        # Sweep: ankle pitch first contact of the whole frame unchanged (-31; the bar alone -38), knee free.
        sf = links[f"{side}_shank"]["parts"][f"{side}_shank_frame"]; rgb = sf[0][2]
        zb = min(min(q[0] for q in x[1][3]) for x in sf if x[0] == "rprism" and x[1][0] == "y" and abs(max(q[1] for q in x[1][3]) - 18.5) < 0.01)
        n0 = len(sf)
        sf.append(PROFI("x", 14.65, 18.5, rrect(ys - 24.7, ys + 24.7, zb - 2.0, zb + 14.0, 0.0), [], rgb))
        sf.append(PROFI("x", -18.5, -14.65, rrect(ys - 24.7, ys + 24.7, zb + 12.0, zb + 22.0, 0.0), [], rgb))
        for g in (-1, 1):
            sf.append(PROFI("x", -18.5, -14.65, rrect(*sorted((ys + g * 18.0, ys + g * 22.5)), zb - 4.0, zb + 12.5, 0.0), [], rgb))
            for sx, xa in ((1, 14.65), (-1, -14.65)):
                z_lo, z_hi = (zb, zb + 14.0) if sx > 0 else (zb + 12.0, zb + 22.0)
                sf.append(PROFI("z", z_lo, z_hi, _tri((xa, ys + g * 21.2), -sx * FIL, -g * FIL), [], rgb))
        out.append(dict(part=f"{side}_shank_frame", front_z=(round(zb - 2, 2), round(zb + 14, 2)), back_z=(round(zb + 12, 2), round(zb + 22, 2)), solids=len(sf) - n0))
        # ---- hip roll U: the clamp walls (x 14.65..20.5) and the U plates (x 20.9..24.75) met only through the 3.0
        # bottom plate (0.4 gap): blocks under the bottom plate fill the gap and reach 13 mm down, 45 deg chamfer
        # (prints +z without support); |y - ys| <= 16 like the U plates (thigh horn / idler pads start at 17)
        ub = links[f"{side}_hip_roll_link"]["parts"][f"{side}_hip_roll_bracket"]; rgb = ub[0][2]
        bp = next(x for x in ub if x[0] == "rprism" and x[1][0] == "z")
        pb, pt = bp[1][1], bp[1][2]
        xs_ = [q[0] for q in bp[1][3]]
        xf, xbk = max(xs_), min(xs_)
        n0 = len(ub)
        for xw, xo in ((20.5, xf), (-20.5, xbk)):
            d = abs(xo - xw)
            # y prism: profile (u = z, v = x)
            ub.append(PROFI("y", ys - 16.0, ys + 16.0, [(pb - 4.0 - d, xw, 0.0), (pt, xw, 0.0), (pt, xo, 0.0), (pb - 4.0, xo, 0.0)], [], rgb))
        out.append(dict(part=f"{side}_hip_roll_bracket", block_z=(round(pb - 4 - 4.25, 2), round(pt, 2)), solids=len(ub) - n0))
        # ---- foot: the horn plate (2.5 thick, x -29.9..-27.4) carried the whole ankle pitch moment out of plane
        # (S 29 mm3 at its root): +4.4 forward from the floor up to 4.9 below the axis (clear of the centre hole and the
        # side screw counterbores; the lowest screw's Ø4.4 counterbore goes through it, M2 x 5 stays) and a 45 deg
        # gusset in front of its root, |y - ys| <= 14.  Full height met the shank back wall at ankle pitch +19 (sweep);
        # this one is free over pitch -60..+35 at roll -20 / 0 / +20.
        so = links[f"{side}_foot"]["parts"][f"{side}_foot_sole"]; rgb = so[0][2]
        hp = next(x for x in so if x[0] == "rprism" and x[1][0] == "x" and abs(x[1][1] + 29.9) < 0.05 and abs(x[1][2] + 27.4) < 0.05)
        xa, xb = hp[1][2], hp[1][2] + 4.4
        z_floor = min(q[1] for q in hp[1][3]); z_top = za - 4.9
        u0, u1 = min(q[0] for q in hp[1][3]), max(q[0] for q in hp[1][3])
        n0 = len(so)
        so.append(PROFI("x", xa - 0.05, xb, rrect(u0, u1, z_floor, z_top, 0.0), [], rgb, [h for h in hp[1][5] if h[1] + h[2] < z_top - 0.3]))
        so.append(PROFI("y", ys - 14.0, ys + 14.0, [(z_floor - 0.5, xb - 0.5, 0.0), (z_floor - 0.5, xb + 10.0, 0.0), (za - 12.4, xb - 0.5, 0.0)], [], rgb))
        out.append(dict(part=f"{side}_foot_sole", horn_plate_x=(round(hp[1][1], 2), round(xb, 2)), gusset_z=(round(z_floor, 2), round(za - 12.4, 2)), solids=len(so) - n0))
    return out


# ---------------------------------------------------------------- assembly durability (owner 2026-11-27, printed parts)
# "joints break, the small snap-together parts break while assembling".  Design rule from now on: the printer is
# coarse (+-0.4 mm, 0.3 layers, blurred 0.4 lines) -> no snaps, no press fits, fit gaps >= 0.4 per side, features
# >= 3 mm where they carry load, walls >= 2, side holes as teardrops, holes printed small and drilled to size.
# * shell beam latch (beam 1.2 x 4.8, 14 long, barb 1.15; root bending across the +z layers) -> 2 M2.5 tapping screws
#   per shell on the leg centre line: 3.6 clearance hole in the shell front, boss d 7 on the frame front face (0.4 to
#   the shell) with a 2.2 pilot through boss + front wall (6.45 deep; an M2.5 x 8 ends 1.25 before the servo case)
# * shell saddle (1.8 mm legs) + frame pad + latch groove dropped (the groove left 2.0 mm around case holes 1 / 2)
# * shell walls 1.5 -> 2.0, inward (own-link gap was >= 0.9); the thigh shell's inner side moves 0.6 outward (0.3 to
#   the shank knee plates -> 0.4)
# * cable J-hooks (0.8 lip, 1.2 opening = a printed snap) -> closed zip-tie tunnel (3.0 x 1.5) in the old footprint
# * yaw hub in the 6805: r 12.4 (0.1 per side) -> 12.1 (0.4), epoxy; ankle bracket 0.4 mm strips dropped (ties hold)
SHELL_T_ADD = 0.5
SHELL_HOLE_D = 3.6          # printed; 3.0 came out closed on the coarse printer (owner 11-30); drill 3.0 in older shells
PILOT_D = 2.2               # printed; drill 2.2-2.3 (M2.5 tapping)
BOSS_D = 7.0
FIT_GAP = 0.4
SHELL_SCREW_Z = {"thigh": (63.0, 72.0), "shank": (-26.0, 2.0)}      # world z (layout A, +20 / +20 legs)
HUB_R_FIT = 12.5 - FIT_GAP
THIGH_SHELL_SHIFT = 0.6


def _drop(cu, cv, r, d=1, n=10):
    """teardrop loop (u, v, 0): circle r with a 45 deg point toward +v (d 1) or -v (d -1)"""
    pts = [(cu, cv + d * r * math.sqrt(2))]
    for t in np.linspace(math.radians(135), math.radians(405), n):
        pts.append((cu + r * math.cos(t), cv + d * r * math.sin(t)))
    if d < 0:
        pts = pts[::-1]
    return [(u, v, 0.0) for u, v in pts]


def _xspan(x):
    a = x[1]
    if a[0] == "x":
        return a[1], a[2]
    k = 0 if a[0] == "z" else 1
    xs = [q[k] for q in a[3]]
    return min(xs), max(xs)


def assembly_durability(links):
    out = dict(shells=[], clips=[], hub=[], ankle_strips=0)
    up = {"thigh": FORCE["thigh_frame"], "shank": FORCE["shank_frame"]}
    for side in ("R", "L"):
        ys = -40.0 if side == "R" else 40.0
        for seg in ("thigh", "shank"):
            P = links[f"{side}_{seg}"]["parts"]
            sh, fr = P[f"{side}_{seg}_shell"], P[f"{side}_{seg}_frame"]
            # -- latch parts out: shell solids between the frame face and the shell front (saddle, bar, beam, barb)
            n_sh = len(sh)
            sh[:] = [x for x in sh if not (x[0] == "rprism" and 17.5 <= _xspan(x)[0] and _xspan(x)[1] <= 22.01)]
            n_latch = n_sh - len(sh)
            pad = lambda x: x[0] == "rprism" and x[1][0] == "z" and {round(q[0], 3) for q in x[1][3]} == {18.5, 21.5}
            n_pad = sum(1 for x in fr if pad(x)); fr[:] = [x for x in fr if not pad(x)]
            n_gr = 0
            for i, x in enumerate(fr):
                a = x[1]
                if x[0] == "rprism" and a[0] == "x" and a[4]:
                    keep = [l for l in a[4] if sorted({round(q[0] - ys, 3) for q in l}) != [-2.6, 2.6]]
                    n_gr += len(a[4]) - len(keep)
                    fr[i] = (x[0], (a[0], a[1], a[2], a[3], keep, a[5]), x[2])
            # -- thigh shell inner side (toward the other leg) sat 0.3 from the shank knee plates (y 24.7 from the leg
            # centre): that side panel + corner move 0.6 outward (gap 0.4 after the 0.5 inner layer), front panel longer
            if seg == "thigh":
                sv_ = 1.0 if side == "R" else -1.0
                for i, x in enumerate(sh):
                    a = x[1]
                    if x[0] != "rprism":
                        continue
                    if a[0] == "y" and abs(a[2] - a[1] - 1.5) < 1e-6 and abs((a[1] + a[2]) / 2) < abs(ys):
                        sh[i] = (x[0], (a[0], a[1] + sv_ * THIGH_SHELL_SHIFT, a[2] + sv_ * THIGH_SHELL_SHIFT, a[3], a[4], a[5]), x[2])
                    elif a[0] == "z" and min(q[0] for q in a[3]) > 11.4 and abs(sum(q[1] for q in a[3]) / len(a[3])) < abs(ys):
                        sh[i] = (x[0], (a[0], a[1], a[2], [(q[0], q[1] + sv_ * THIGH_SHELL_SHIFT) + tuple(q[2:]) for q in a[3]], a[4], a[5]), x[2])
                    elif a[0] == "x" and abs(a[1] - 22.0) < 1e-6:
                        ue = max(q[0] for q in a[3]) if side == "R" else min(q[0] for q in a[3])
                        sh[i] = (x[0], (a[0], a[1], a[2], [((q[0] + sv_ * THIGH_SHELL_SHIFT) if abs(q[0] - ue) < 1e-6 else q[0],) + tuple(q[1:]) for q in a[3]], a[4], a[5]), x[2])
            # -- shell walls 1.5 -> 2.0 inward: an inner layer on every flat panel and corner
            rgb = sh[0][2]; add = []
            for x in sh:
                a = x[1]
                if x[0] != "rprism":
                    continue
                if a[0] == "x" and abs(a[1] - 22.0) < 1e-6 and abs(a[2] - 23.5) < 1e-6:
                    add.append(PROFI("x", 22.0 - SHELL_T_ADD, 22.05, a[3], [], rgb))
                elif a[0] == "y" and abs(a[2] - a[1] - 1.5) < 1e-6:
                    lo, hi = (a[1] - SHELL_T_ADD, a[1] + 0.05) if a[1] > ys else (a[2] - 0.05, a[2] + SHELL_T_ADD)
                    add.append(PROFI("y", lo, hi, a[3], [], rgb))
            # corners: annulus sectors r 10.5..12 about (11.5, c +- (B - 12)) -> inner ring r 10.0..10.55
            for x in [x for x in sh if x[0] == "rprism" and x[1][0] == "z" and max(q[0] for q in x[1][3]) > 23.4
                      and min(q[0] for q in x[1][3]) > 11.4]:
                a = x[1]; vs = [q[1] for q in a[3]]
                pv = sum(vs) / len(vs) > ys                    # +v corner: v from its centre up
                vc, (a0d, a1d) = (min(vs), (0, 90)) if pv else (max(vs), (270, 360))
                ring = PROFI("z", a[1], a[2], annulus_sector(11.5, vc, 10.5 - SHELL_T_ADD, 10.55, a0d, a1d), [], rgb)
                # the shank shell's inner corner is cut at SHANK_SHELL_IN like the shell (widen_ranges)
                if seg == "shank":
                    s_ = -1 if side == "R" else 1
                    ring = _cut(ring, (0.0, -s_ * 1.0, 0.0), -s_ * (ys - s_ * SHANK_SHELL_IN))
                if ring is not None:
                    add.append(ring)
            sh += add
            # -- screws: shell hole (teardrop up, shells print +z) through both front layers; frame boss + pilot
            d_fr = 1 if up[seg] == "+z" else -1
            recs = []
            for zc in SHELL_SCREW_Z[seg]:
                for i, x in enumerate(sh):
                    a = x[1]
                    if x[0] == "rprism" and a[0] == "x" and a[1] >= 21.4 and _inside_loop(x, ys, zc, SHELL_HOLE_D / 2 + 1.0):
                        sh[i] = (x[0], (a[0], a[1], a[2], a[3], list(a[4]) + [orient(_drop(ys, zc, SHELL_HOLE_D / 2, 1), False)], a[5]), x[2])
                wall = []
                for i, x in enumerate(fr):
                    a = x[1]
                    if x[0] == "rprism" and a[0] == "x" and a[1] >= 14.6 and a[2] <= 18.55 and _inside_loop(x, ys, zc, PILOT_D / 2 + 1.0):
                        fr[i] = (x[0], (a[0], a[1], a[2], a[3], list(a[4]) + [orient(_drop(ys, zc, PILOT_D / 2, d_fr), False)], a[5]), x[2])
                        wall.append((round(a[1], 2), round(a[2], 2)))
                x1 = 22.0 - SHELL_T_ADD - FIT_GAP
                fr.append(PROFI("x", 18.45, x1, _drop(ys, zc, BOSS_D / 2, -d_fr), [_drop(ys, zc, PILOT_D / 2, d_fr)], fr[0][2]))
                x_in = min(w[0] for w in wall) if wall else 18.5
                recs.append(dict(z=zc, wall_layers=wall, pilot_depth_mm=round(x1 - x_in, 2), thread_m25x8_mm=round(x1 - (23.5 - 8.0), 2),
                                 tip_to_case_mm=round(23.5 - 8.0 - 14.25, 2)))
            out["shells"].append(dict(part=f"{side}_{seg}_shell", latch_solids=n_latch, pads=n_pad, grooves=n_gr, wall_layers=len(add), screws=recs))
            # -- cable J-hook -> closed zip-tie tunnel (y prism, profile (z, x)), same footprint
            clip = [x for x in fr if x[0] == "rprism" and x[1][0] == "z" and _xspan(x)[1] <= -18.45 and _xspan(x)[0] >= -22.1]
            if clip:
                z0, z1 = clip[0][1][1], clip[0][1][2]; zc = (z0 + z1) / 2; xb = -18.5
                fr[:] = [x for x in fr if not any(x is c for c in clip)]
                fr.append(PROFI("y", ys - 3.3, ys + 3.2, rrect(z0, z1, xb - 3.5, xb + 0.5, 1.0),
                                [rrect(zc - 1.5, zc + 1.5, xb - 1.5, xb + 0.2, 0.3)], fr[0][2]))
                out["clips"].append(dict(part=f"{side}_{seg}_frame", z=(round(z0, 2), round(z1, 2)), removed=len(clip), tunnel_mm=(3.0, 1.5)))
        # -- ankle pitch servo back holes (R 11 / 12, L 1 / 2 at z_s 28) came out with the back wall cut for ankle
        # pitch + (wall top 1 mm above the hole centre): a bar 19 wide up to 3.8 above the hole centre on the back
        # wall (2.5 mm of wall over the hole).  Sweep 2026-11-27: first contact foot +32 vs the frame's +30 (unchanged)
        fr_s = links[f"{side}_shank"]["parts"][f"{side}_shank_frame"]
        sv_ap = X.servo_frames(links)[f"{side}_ankle_pitch_servo_XC430"]
        hs = []
        for hn in range(1, 15):
            p, n = X.HOLES[hn - 1]; pw, nw = X.to_world(sv_ap, p, n)
            if nw[0] < -0.9:
                hs.append((hn, pw))
        hs = [(hn, pw) for hn, pw in hs if abs(pw[2] - max(q[2] for _, q in hs)) < 0.01]       # the row far from the horn
        zc = hs[0][1][2]
        # the cut wall piece under it (z_hole - 1.0 .. top, no hole) would close the holes: dropped in the bar's band
        inside_bar = lambda x: x[1][0] == "x" and x[1][2] <= -14.6 and min(q[1] for q in x[1][3]) >= zc - 3.0 - 1e-6 \
            and max(q[1] for q in x[1][3]) <= zc + 3.8 + 1e-6
        n_cut = _split_mid(fr_s, inside_bar, 0, ys - 9.5, ys + 9.5, (0.0, 0.0, 1.0), zc - 3.0)
        fr_s.append(PROFI("x", -18.5, -14.65, rrect(ys - 9.5, ys + 9.5, zc - 3.0, zc + 3.8, 1.0), [], fr_s[0][2],
                          [(pw[1], pw[2], B19.CASE_HOLE_D / 2) for _, pw in hs]))
        out.setdefault("ankle_pitch_back_holes", []).append(dict(side=side, holes=[hn for hn, _ in hs], z=round(zc, 2), bar_top=round(zc + 3.8, 2), wall_pieces_cut=n_cut))
        # -- yaw hub: 0.4 per side in the 6805 bore, epoxy
        yb = links[f"{side}_hip_yaw_link"]["parts"][f"{side}_hip_yaw_bracket"]
        for i, x in enumerate(yb):
            a = x[1]
            if x[0] == "rprism" and a[0] == "z" and a[1] >= 212.9:
                us = [q[0] for q in a[3]]
                if abs((max(us) - min(us)) / 2 - (12.5 - FIT_PLUS)) < 1e-6:
                    yb[i] = (x[0], (a[0], a[1], a[2], _ring(0.0, ys, HUB_R_FIT), a[4], a[5]), x[2])
                    out["hub"].append((side, round(a[1], 2), round(a[2], 2), HUB_R_FIT))
        # -- ankle bracket: the 0.5 strips (x -68.4..-67.9) left from v20; the ankle_back ties cover them below the slots
        ab = links[f"{side}_ankle_link"]["parts"][f"{side}_ankle_bracket"]
        strip = lambda x: x[0] == "rprism" and x[1][0] == "x" and abs(x[1][1] + 68.4) < 1e-6 and abs(x[1][2] + 67.9) < 1e-6
        out["ankle_strips"] += sum(1 for x in ab if strip(x)); ab[:] = [x for x in ab if not strip(x)]
    return out


# ---------------------------------------------------------------- print robustness (STATUS 10 left 1-3, 2026-11-27)
# Section stress = design-solid sections in the print layer planes (fdm_joints method, sim/robust/strength_v20A.py
# props(), M = max(ankle pitch, ankle roll) of strength_v20A.json); ranges = static first-contact sweep, margin 0, 1 deg.
# * foot: the horn plate (2.5) + doubler (4.4) carried the ankle pitch moment over 7 mm of depth: a block in front of the
#   plate from the sole up to 3 below the ankle axis and fins |dy| 11..14 up to 3 above it beside the side horn screws,
#   |dy| <= 14 like the plate (wider meets the bracket side plates at ankle roll < 32).  The front follows the room the
#   shank leaves: every front point stays 0.4 clear of the shank walls, the pitch servo case and the shank cable tunnel
#   (boxes read from the model) at ankle roll -22..+22 x pitch -52..+31 (frame <-> foot was the first contact at +30).
#   A centre slot |dy| < 4 above 11 below the axis keeps the lowest horn screw open to the driver; the doubler's front
#   2 mm goes where the bigger shank tunnel would come nearer than 0.4 (|dy| < 7, above 8.5 below the axis).
#   Behind the plate a ring around the roll horn disc (0.4 to the disc and to the servo case face) down to the block
#   under the servo; in the horn zone wings |dy| 14..17.5, a 1.5 front layer and the centre hole closed in front of
#   the hub (between the lowest and the side horn screws the section still carries most of the moment).
# * ankle bracket: case holes 1 / 2 / 11 / 12 (z_s -28 row) get screws: side plate ears up to 4.5 above that row,
#   spacers between the ears and the case (V bottom, prints +x without support), pillars under the ears on the plate
#   band (the cable route between case and plate stays open); the side plates rise to 22 above the ankle axis from
#   the ears to the pitch horn pads (bending about y was the weak axis).  M2.5 x 10, counterbore, like the lower row
#   (print_fill).
# * shank / thigh cable tunnels: bar and the walls above / below the tie slot 1.5 / 2.0 -> 3.0 (slot 3.0 x 1.5 kept).
# * teardrops on every hole whose axis is horizontal in the part's print orientation (flat top where the point would
#   come nearer than DROP_LIG to another hole or the outline); 45 deg fillets on the new joints.
FOOT_SLOT = 4.0
FOOT_HALF = 14.0
FOOT_FIN_IN = 11.0
FOOT_CAP_X = -12.0
FOOT_ROLL, FOOT_PITCH_UP = 22.0, 31.0       # sweep for the block front: joint limits + 2, + side up to 31
EAR_HOLE_BACK, EAR_HOLE_TOP = 4.5, 4.5     # ear material behind / above the upper case holes (hole r 1.6)
BR_TOP_REL = 22.0
TUNNEL_WALL = 3.0
DROP_LIG = 0.8
LEG_PIECES = ("hip_yaw_bracket", "hip_roll_bracket", "thigh_frame", "thigh_shell", "shank_frame", "shank_shell",
              "ankle_bracket", "foot_sole")


def _shank_boxes(links, side, ys, za):
    """shank solids the foot can reach, as (x0, x1, zr0, zr1, |dy| max) about the ankle axis: frame walls (x prisms
    on the servo faces, open upward), the cable tunnel, the ankle pitch servo case"""
    sf = links[f"{side}_shank"]["parts"][f"{side}_shank_frame"]
    out = []
    for x in sf:
        if x[0] != "rprism":
            continue
        a = x[1]
        if a[0] == "x" and (-18.6 <= a[1] and a[2] <= -14.6 or 14.6 <= a[1] and a[2] <= 18.6):
            out.append((a[1], a[2], min(q[1] for q in a[3]) - za, 1e9, max(abs(q[0] - ys) for q in a[3])))
        elif a[0] == "y" and a[4] and abs(a[1] - (ys - 3.3)) < 1e-6:
            zs_, xs_ = [q[0] for q in a[3]], [q[1] for q in a[3]]
            out.append((min(xs_), max(xs_), min(zs_) - za, max(zs_) - za, max(abs(a[1] - ys), abs(a[2] - ys))))
    fr = X.servo_frames(links)[f"{side}_ankle_pitch_servo_XC430"]
    P = np.array([X.to_world(fr, np.array([cx, cy, cz]), np.zeros(3))[0] for cx in X.CASE["x"] for cy in X.CASE["y"] for cz in X.CASE["z"]])
    out.append((P[:, 0].min(), P[:, 0].max(), P[:, 2].min() - za, 1e9, np.abs(P[:, 1] - ys).max()))
    return out


def _foot_clear(boxes, x, zr, dy):
    """True if foot point (x, dy, zr) stays FIT_GAP clear of the boxes over ankle roll x pitch"""
    ph = np.radians(np.linspace(-FOOT_ROLL, FOOT_ROLL, 11)); th = np.radians(np.arange(-52.0, FOOT_PITCH_UP + 0.01, 1.0))
    yp = np.repeat(np.abs(dy * np.cos(ph) - zr * np.sin(ph)), len(th)); zp = np.repeat(dy * np.sin(ph) + zr * np.cos(ph), len(th))
    T = np.tile(th, len(ph))
    X2 = x * np.cos(T) + zp * np.sin(T); Z2 = -x * np.sin(T) + zp * np.cos(T)
    g = FIT_GAP
    for x0, x1, z0, z1, ym in boxes:
        if ((X2 >= x0 - g) & (X2 <= x1 + g) & (Z2 >= z0 - g) & (Z2 <= z1 + g) & (yp <= ym + g)).any():
            return False
    return True


def _foot_prof(boxes, za, x_back, z0, z1, dys, step=0.5):
    """y-prism loop (u = z, v = x): back x_back, front as far forward as _foot_clear allows for every dy in dys
    (0.25 steps, FOOT_CAP_X at most; each vertex takes the worst of its neighbours)"""
    zs = list(np.arange(z0, z1, step)) + [z1]
    xf = []
    for z in zs:
        best = x_back
        for x in np.arange(x_back + 0.25, FOOT_CAP_X + 1e-6, 0.25):
            if not all(_foot_clear(boxes, x, z - za, dy) for dy in dys):
                break
            best = x
        xf.append(best)
    xf = [min(xf[max(i - 1, 0):i + 2]) for i in range(len(xf))]
    return [(zs[0], x_back, 0.0)] + [(float(z), float(x), 0.0) for z, x in zip(zs, xf)] + [(zs[-1], x_back, 0.0)]


def _drop_cap(cu, cv, r, d, h=None, swap=False, n=10):
    """teardrop loop (u, v, 0) with the point toward d * v (d * u if swap), point cut flat at h above the centre"""
    pts = [(p[0], p[1]) for p in _drop(0.0, 0.0, r, 1, n)]
    if h is not None and h < r * math.sqrt(2) - 1e-6:
        w = r * math.sqrt(2) - h                   # pts: point, 135 deg ... 405 deg (ccw)
        pts = [(w, h), (-w, h)] + pts[1:]
    out = []
    for a, b in pts:
        b = d * b
        out.append((cu + b, cv + a, 0.0) if swap else (cu + a, cv + b, 0.0))
    return out


def _seg_dist(P, A, B):
    """distance of points P (N, 2) to segment AB"""
    AB = B - A; t = np.clip(((P - A) @ AB) / max(AB @ AB, 1e-12), 0.0, 1.0)
    return np.linalg.norm(P - (A + np.outer(t, AB)), axis=1)


def _loop_dist(P, L):
    L = np.asarray(L, float)
    return min(_seg_dist(P, L[i], L[(i + 1) % len(L)]).min() for i in range(len(L)))


def _drop_fits(sol, loop, skip_hole, lig):
    """teardrop loop stays >= lig inside the outline and from the other holes / inner loops (or no nearer than the
    round hole already was)"""
    from matplotlib.path import Path
    s = build4.sampled(sol)
    outer = np.asarray(s[1][3])[:, :2]
    P = np.asarray([q[:2] for q in loop], float)
    dense = np.concatenate([np.linspace(P[i], P[(i + 1) % len(P)], 6, endpoint=False) for i in range(len(P))])
    cu, cv, r = skip_hole
    t = np.linspace(0, 2 * math.pi, 36, endpoint=False)
    circ = np.c_[cu + r * np.cos(t), cv + r * np.sin(t)]
    if not Path(outer).contains_points(dense).all():
        return False
    ref = lambda geo: min(lig, geo(circ))
    if _loop_dist(dense, outer) < ref(lambda C: _loop_dist(C, outer)) - 1e-6:
        return False
    for h in s[1][4]:
        if (abs(h[0] - cu) < 1e-6 and abs(h[1] - cv) < 1e-6 and abs(h[2] - r) < 1e-6):
            continue
        dc = lambda C, h=h: (np.hypot(C[:, 0] - h[0], C[:, 1] - h[1]) - h[2]).min()
        if dc(dense) < ref(dc) - 1e-6:
            return False
    for L in (s[1][5] if s[0] == "prismh" else []):
        L = np.asarray(L)[:, :2]
        if _loop_dist(dense, L) < ref(lambda C, L=L: _loop_dist(C, L)) - 1e-6 or Path(L).contains_points(dense).any():
            return False
    return True


def _teardrops(ss, up):
    """round holes of the rprisms whose axis is horizontal in print orientation `up` ('+z', '-x', ...) -> teardrop inner
    loops pointing up; flat top where the point does not fit; returns counts"""
    ku, sg = "xyz".index(up[1]), (1 if up[0] == "+" else -1)
    cnt = dict(drop=0, flat=0, round=0)
    for i, x in enumerate(ss):
        if x[0] != "rprism" or x[1][0] == up[1] or not x[1][5]:
            continue
        axn, a0, a1, outer, inn, holes = x[1]
        iu, iv = UVI[axn]
        swap = ku == iu
        keep, new = [], list(inn)
        for h in holes:
            cu, cv, r = h
            n = 16 if r > 3.0 else 10
            done = False
            if _inside_loop(x, cu, cv, r + 0.05):
                hmax = r * math.sqrt(2)
                for hh in [hmax] + list(np.arange(hmax - 0.1, r - 1e-6, -0.1)) + [r]:
                    lp = _drop_cap(cu, cv, r, sg, None if hh >= hmax else hh, swap, n)
                    if _drop_fits(x, lp, h, DROP_LIG):
                        new.append(orient(lp, False)); done = True
                        cnt["drop" if hh >= hmax else "flat"] += 1
                        break
            if not done:
                keep.append(h); cnt["round"] += 1
        ss[i] = (x[0], (axn, a0, a1, outer, new, keep), x[2])
    return cnt


def print_robust(links, joints):
    J = {j["name"]: j for j in joints}
    out = dict(foot=[], bracket=[], tunnels=[], teardrops={})
    frames = X.servo_frames(links)
    for side in ("R", "L"):
        ys = -40.0 if side == "R" else 40.0
        s = -1 if side == "R" else 1
        za = J[f"{side}_ankle_pitch"]["point_mm"][2]
        # ---- cable tunnels: 3 mm bar and walls around the 3.0 x 1.5 tie slot
        for seg in ("thigh", "shank"):
            fr_ = links[f"{side}_{seg}"]["parts"][f"{side}_{seg}_frame"]
            for i, x in enumerate(fr_):
                a = x[1]
                if x[0] == "rprism" and a[0] == "y" and abs(a[1] - (ys - 3.3)) < 1e-6 and abs(a[2] - (ys + 3.2)) < 1e-6 and len(a[4]) == 1:
                    zc = (min(q[0] for q in a[3]) + max(q[0] for q in a[3])) / 2
                    xw = -18.5
                    xr, xf_ = xw - 1.5 - TUNNEL_WALL, xw + 0.5
                    # 45 deg underside on the print-down side (no support), 3.2 from the slot corner
                    dn = 1 if FORCE[f"{seg}_frame"] == "+z" else -1
                    zd, zu = zc - dn * (1.5 + TUNNEL_WALL), zc + dn * (1.5 + TUNNEL_WALL)
                    zA = zd - dn * 3.5
                    loop = [(zA, xf_, 0.0), (zu, xf_, 0.0), (zu, xr, 0.0), (zA + dn * (xf_ - xr), xr, 0.0)]
                    fr_[i] = PROFI("y", a[1], a[2], loop, [rrect(zc - 1.5, zc + 1.5, xw - 1.5, xw + 0.2, 0.3)], x[2])
                    out["tunnels"].append(dict(part=f"{side}_{seg}_frame", z=tuple(sorted((round(zA, 2), round(zu, 2)))), x=(xr, xf_)))
        # ---- foot block (after the tunnels: their new outline is one of the boxes)
        boxes = _shank_boxes(links, side, ys, za)
        so = links[f"{side}_foot"]["parts"][f"{side}_foot_sole"]; rgb = so[0][2]
        hp = next(x for x in so if x[0] == "rprism" and x[1][0] == "x" and abs(x[1][1] + 29.9) < 0.05 and abs(x[1][2] + 27.4) < 0.05)
        sole_top = max(x[1][2] for x in so if x[0] == "rprism" and x[1][0] == "z" and x[1][2] < za - 15 and max(q[0] for q in x[1][3]) > 50)
        xb, z0 = hp[1][2] - 0.05, sole_top - 0.5
        n0 = len(so)
        bands = [((-FOOT_SLOT - 0.05, FOOT_SLOT + 0.05), (z0, za - 11.0), (0.0, 2.0, 4.05)),
                 ((FOOT_SLOT, 7.0), (z0, za - 3.0), (4.0, 5.5, 7.0)), ((-7.0, -FOOT_SLOT), (z0, za - 3.0), (4.0, 5.5, 7.0)),
                 ((7.0, FOOT_HALF), (z0, za - 3.0), (7.0, 10.5, FOOT_HALF)), ((-FOOT_HALF, -7.0), (z0, za - 3.0), (7.0, 10.5, FOOT_HALF)),
                 ((FOOT_FIN_IN, FOOT_HALF), (za - 3.05, za + 3.0), (FOOT_FIN_IN, FOOT_HALF)), ((-FOOT_HALF, -FOOT_FIN_IN), (za - 3.05, za + 3.0), (FOOT_FIN_IN, FOOT_HALF))]
        fronts = []
        for (d0, d1), (za_, zb_), dys in bands:
            lp = _foot_prof(boxes, za, xb, za_, zb_, dys)
            so.append(PROFI("y", ys + d0, ys + d1, lp, [], rgb))
            fronts.append(dict(dy=(d0, d1), z=(round(za_, 2), round(zb_, 2)), x_front=(round(min(q[1] for q in lp[1:-1]), 2), round(max(q[1] for q in lp[1:-1]), 2))))
        # back ring: behind the plate around the roll horn disc (r 10.25 + FIT_GAP) down to the block under the servo,
        # FIT_GAP in front of the roll servo case face (that face is a plane normal to the roll axis: no contact in
        # roll), up to 3 above the axis (the hole stays open upward there: no overhang)
        frr = frames[f"{side}_ankle_roll_servo_XM430"]
        x_case = float(frr["O"][0] + frr["Z"][0] * 17.0)
        rr, zt = 10.25 + FIT_GAP, za + 3.0
        bk = next(x for x in so if x[0] == "rprism" and x[1][0] == "z" and abs(max(q[0] for q in x[1][3]) - hp[1][2]) < 0.05)
        t0 = math.degrees(math.asin((zt - za) / rr))
        arc = [(ys + rr * math.cos(math.radians(a)), za + rr * math.sin(math.radians(a)), 0.0) for a in np.linspace(t0, -180.0 - t0, 25)]
        ring = [(ys - FOOT_HALF, bk[1][2] - 0.05, 0.0), (ys + FOOT_HALF, bk[1][2] - 0.05, 0.0), (ys + FOOT_HALF, zt, 0.0)] + arc + [(ys - FOOT_HALF, zt, 0.0)]
        so.append(PROFI("x", x_case + FIT_GAP, hp[1][1] + 0.05, ring, [], rgb))
        # horn zone (between the lowest and the side horn screws the section carries most of the moment):
        # * wings |dy| 14..17.5 from the ring back face to the plate front, 45 deg underside (prints +z), up to 1 above
        #   the axis (the bracket side plates allow |dy| 17.5 from 13 below the axis at ankle roll 32)
        # * front layer 1.5 on the plate over |dy| <= 14, 3 below .. 3 above the axis, side screw driver holes r 2.5
        # * the plate's centre hole only as deep as the hub needs (front 2 mm closed; hub tip 0.7 behind it)
        for g in (-1, 1):
            w = [(ys + g * (FOOT_HALF - 0.05), za - 16.5, 0.0), (ys + g * 17.5, za - 13.05, 0.0), (ys + g * 17.5, za + 1.0, 0.0), (ys + g * (FOOT_HALF - 0.05), za + 1.0, 0.0)]
            so.append(PROFI("x", x_case + FIT_GAP, hp[1][2], w, [], rgb))
        side_sc = [h for h in hp[1][5] if abs(h[1] - za) < 0.05 and abs(abs(h[0] - ys) - 8.0) < 0.05]
        so.append(PROFI("x", hp[1][2] - 0.05, hp[1][2] + 1.5, rrect(ys - FOOT_HALF, ys + FOOT_HALF, za - 3.0, za + 3.0, 0.0), [], rgb,
                        [(h[0], h[1], 2.5) for h in side_sc]))
        k7 = next(i for i, x in enumerate(so) if x is hp)
        ctr = [h for h in hp[1][5] if abs(h[0] - ys) < 0.05 and abs(h[1] - za) < 0.05]
        a = hp[1]
        so[k7] = PROFI("x", a[1], a[1] + 0.55, a[3], a[4], hp[2], a[5])
        so.insert(k7 + 1, PROFI("x", a[1] + 0.5, a[2], a[3], a[4], hp[2], [h for h in a[5] if h not in ctr]))
        hp = so[k7 + 1]
        # doubler: front 2 mm out where the shank tunnel would come nearer than FIT_GAP (notch through the top edge)
        k = next(i for i, x in enumerate(so) if x[0] == "rprism" and x[1][0] == "x" and abs(x[1][1] - (hp[1][2] - 0.05)) < 0.01)
        axn, a0, a1, outer, inn, holes = so[k][1]
        u0, u1 = min(q[0] for q in outer), max(q[0] for q in outer); v0, v1 = min(q[1] for q in outer), max(q[1] for q in outer)
        zn, wn = za - 8.5, 7.0
        notch = [(u0, v0, 0.0), (u1, v0, 0.0), (u1, v1, 0.0), (ys + wn, v1, 0.0), (ys + wn, zn, 0.0),
                 (ys - wn, zn, 0.0), (ys - wn, v1, 0.0), (u0, v1, 0.0)]
        xn = a1 - 2.0
        so[k] = PROFI("x", a0, xn + 0.05, outer, inn, so[k][2], holes)
        so.insert(k + 1, PROFI("x", xn, a1, notch, [], so[k][2], [h for h in holes if not (abs(h[0] - ys) + h[2] < wn and h[1] + h[2] > zn)]))
        out["foot"].append(dict(side=side, bands=fronts, doubler_notch=dict(x=round(xn, 2), z=round(zn, 2), half=wn), solids=len(so) - n0 + 1,
                                shank_boxes=[tuple(round(float(v), 2) for v in bx) for bx in boxes]))
        # ---- ankle bracket: upper row of roll servo case holes
        ab = links[f"{side}_ankle_link"]["parts"][f"{side}_ankle_bracket"]; rgb = ab[0][2]
        fr = frames[f"{side}_ankle_roll_servo_XM430"]
        up_holes = []
        for hn in range(1, 15):
            p, nrm = X.HOLES[hn - 1]; pw, nw = X.to_world(fr, p, nrm)
            if abs(nw[1]) > 0.9 and pw[2] > za + 20.0:
                up_holes.append((hn, pw, nw))
        hz = up_holes[0][1][2]; hxs = sorted({round(float(pw[0]), 3) for _, pw, _ in up_holes})
        plates = [x for x in ab if x[0] == "rprism" and x[1][0] == "y" and abs(x[1][2] - x[1][1] - 4.0) < 0.01
                  and min(q[1] for q in x[1][3]) < -60 and max(q[1] for q in x[1][3]) > 10]
        spacers = [x for x in ab if x[0] == "rprism" and x[1][0] == "y" and abs(min(q[1] for q in x[1][3]) - min(q[1] for q in plates[0][1][3])) < 0.01
                   and abs(max(q[0] for q in x[1][3]) - min(q[0] for q in x[1][3]) - 8.0) < 0.01]
        zpt = max(q[0] for q in plates[0][1][3])
        xh0, xh1 = hxs[0], hxs[-1]
        x_back, z_top = xh0 - EAR_HOLE_BACK, hz + EAR_HOLE_TOP
        zt2 = za + BR_TOP_REL
        xc = xh1 + 1.0 + (z_top - zt2)                    # 45 deg top chamfer from above the front hole down to zt2
        ear = [(zpt - 0.5, x_back, 0.0), (z_top, x_back, 0.0), (z_top, xh1 + 1.0, 0.0), (zt2, xc, 0.0), (zt2, -10.0, 0.0),
               (zpt + 1.0, -10.0 + (zt2 - zpt - 1.0), 0.0), (zpt - 0.5, -10.0 + (zt2 - zpt - 1.0), 0.0)]
        hr = B19.CASE_HOLE_D / 2
        drops = lambda: [_drop_cap(hz, hx, hr, 1) for hx in hxs]          # (u z, v x): point toward +x (prints +x)
        n0 = len(ab)
        for pl in plates:
            ab.append(PROFI("y", pl[1][1], pl[1][2], ear, drops(), rgb))
        for sp in spacers:
            xv = xh0 - 5.5
            y0, y1 = sp[1][1], sp[1][2]
            y0, y1 = (y0 - 0.5, y1) if abs(y0 - ys) > abs(y1 - ys) else (y0, y1 + 0.5)        # 0.5 into the ear
            ab.append(PROFI("y", y0, y1, [(hz, xv, 0.0), (hz - 4.0, xv + 4.0, 0.0), (hz - 4.0, xh1 + 4.0, 0.0),
                                                     (hz + 4.0, xh1 + 4.0, 0.0), (hz + 4.0, xv + 4.0, 0.0)], drops(), rgb))
        # pillars under the ears on the plate band (from the bed at the back plate; inner one inside the 45 deg corner cut)
        xbed = min(x[1][1] for x in ab if x[0] == "rprism" and x[1][0] == "x")
        xbp = min(q[0] for x in ab if x[0] == "rprism" and x[1][0] == "z" for q in x[1][3])     # back face of the ties
        for pl in plates:
            y0, y1 = pl[1][1], pl[1][2]
            outer_pl = abs((y0 + y1) / 2 - ys) > 0 and ((y0 + y1) / 2 - ys) * s > 0
            if outer_pl:
                poly = rrect(xbed, x_back + 0.05, y0, y1, 0.0)
            else:
                yc = ys - s * 19.0                                          # 45 deg inner-back corner cut (ankle_back_reinforce)
                ya, yb_ = (y0, y1) if s < 0 else (y1, y0)                 # ya: toward the leg centre
                poly = [(xbp + abs(ya - yc), ya, 0.0), (x_back + 0.05, ya, 0.0), (x_back + 0.05, yb_, 0.0), (xbp + abs(yb_ - yc), yb_, 0.0)]
            ab.append(PROFI("z", zpt - 0.5, z_top, poly, [], rgb))
        out["bracket"].append(dict(side=side, holes=[hn for hn, _, _ in up_holes], hole_z=round(hz, 2), hole_x=hxs, ear=(round(x_back, 2), round(z_top, 2)),
                                   plate_top=round(zt2, 2), spacers=len(spacers), plates=len(plates), solids=len(ab) - n0))
    # ---- teardrops (print directions as export_parts: FORCE)
    for ln, L in links.items():
        for pn, ss in L["parts"].items():
            key = next((k for k in LEG_PIECES if pn.endswith(k) and pn[:2] in ("R_", "L_")), None)
            if key:
                out["teardrops"][pn] = _teardrops(ss, FORCE[key])
    return out


# ---------------------------------------------------------------- no support (owner 2026-11-28: "support under a joint
# breaks the joint when it is pulled off").  export_parts voxel check, ankle bracket (prints +x, back plate on the bed):
# * the 1.5 mm back extension stops 16 from the leg centre, the layer above reaches the 45 deg inner corner cut (3 mm
#   ledge, 65 mm2): wedge on the bed from the extension's edge to the cut plane (the plane continued 1.5 mm back)
# * the inner side plate's back end (x -68, 4 mm thick, r 10 corners) sat on the tie / back plate only along its
#   servo-side face (4 mm ledge, 26 mm2): fill under it from the bed, bounded by the 45 deg line through the plate's
#   own back corner (the corner already reaches that line, so hip yaw keeps its first contact), only over the plate's
#   flat back face +- 3.5 (the r 10 corners rise steeper than 45 deg beyond it)
# * the inner ear pillar starts on the cut plane at x -68 above the back plate (its edge hung in the air, 11 mm2):
#   column on the bed behind the servo up to the plane (servo-side face 0.25 off the case side plane, x <= -68: the
#   case cable slots open at x > -68 and stay free); servo-side face moved to 17.4 from the leg centre (NS_COL_CASE,
#   2026-11-28: the column took the knee's first contact from the ankle roll servo)
# Left as they are: the spacers' 45 deg V tips (8.4 mm lines across the cable gaps, 2 x 9.4 mm2): supporting them
# would close the gap between the case and the side plates that the cables use.
NS_FILL_HALF = 5.0          # fill band: plate back face centre +- (flat 1.5 + 3.5)
NS_COL_CASE = 17.4          # column face from the leg centre: 14.5 (case side 14.25) -> 17.4 (2026-11-28): at full knee
                            # the hip pitch servo (|y - c| >= 23.0 world) and the hip roll bracket pass behind the ankle
                            # roll servo through |y - c| 14.5 .. 17.4 of the column and hit it first (knee first contact
                            # at hip pitch -117: 113.84 -> 112.5, at -60: 109.72 -> 108.69); 0.4 clear of the servo now.
                            # The pillar edge strip left above the plane (2.9 mm, one side joined) is under the 3 mm ledge


def no_support(links):
    out = []
    for i, side in enumerate(("R", "L")):
        s = -1 if side == "R" else 1
        ys = 40.0 * s
        ab = links[f"{side}_ankle_link"]["parts"][f"{side}_ankle_bracket"]; rgb = ab[0][2]
        lb = LOG["ankle_back"][i]; lr = LOG["print_robust"]["bracket"][i]
        xb, a0 = lb["back_extra_x"]                      # bed (back extension) and the back plate's back face
        y_cut, xp = lb["inner_cut"]                      # cut plane at the back face; x where it meets the plate
        ext = next(x for x in ab if x[0] == "rprism" and x[1][0] == "x" and abs(x[1][1] - xb) < 0.01)
        zbot, ztop = min(q[1] for q in ext[1][3]), max(q[1] for q in ext[1][3])
        z_ear = lr["ear"][1]
        y_pl, y_face = ys - s * 23.0, ys - s * 27.0       # inner plate: servo-side face, outer face
        yP = lambda x: y_cut - s * (x - a0)              # 45 deg cut plane (ankle_back_reinforce / widen_ranges)
        yC = lambda x: yP(x) - s * 4.0                   # parallel line through the plate's back corner (xp, y_face)
        y16 = ys - s * (16.0 - 0.05)                     # 0.05 into the back extension
        y_lo = ys - s * NS_COL_CASE
        n0 = len(ab)
        # wedge (whole back plate height)
        ab.append(PROFI("z", zbot, ztop, [(xb, y16, 0.0), (xb, yP(xb), 0.0), (a0, yP(a0), 0.0), (a0 + 0.05, yP(a0), 0.0),
                                          (a0 + 0.05, y16, 0.0)], [], rgb))
        # fill under the plate end: between the cut plane (0.1 into the wedge / back plate / tie) and the corner line,
        # 0.05 into the plate band
        zc = (zbot + ztop) / 2
        zf = (zc - NS_FILL_HALF, zc + NS_FILL_HALF)
        ab.append(PROFI("z", zf[0], zf[1], [(xb, yP(xb) + s * 0.1, 0.0), (xb, yC(xb), 0.0), (xp, y_face, 0.0), (xp + 0.05, y_face, 0.0),
                                            (xp + 0.05, y_pl, 0.0), (xp, y_pl + s * 0.1, 0.0)], [], rgb))
        # column under the ear pillar's edge (from the back plate top - 0.5 like the pillar), 0.1 into the pillar
        zc0 = ztop - 0.5
        ab.append(PROFI("z", zc0, z_ear, [(xb, y_lo, 0.0), (xb, yP(xb), 0.0), (xp, y_pl, 0.0), (xp + 0.1, y_pl - s * 0.05, 0.0),
                                          (xp + 0.1, y_lo, 0.0)], [], rgb))
        out.append(dict(side=side, wedge=dict(x=(xb, a0), y=(round(y16, 2), round(yP(xb), 2)), z=(round(zbot, 2), round(ztop, 2))),
                        fill=dict(x=(xb, xp), y_corner=(round(yC(xb), 2), y_face), z=tuple(round(v, 2) for v in zf)),
                        column=dict(x=(xb, xp), y=(round(y_lo, 2), round(yP(xb), 2), y_pl), z=(round(zc0, 2), round(z_ear, 2))),
                        solids=len(ab) - n0))
    return out


# ---------------------------------------------------------------- shank frame: closed neck, no support (owner 2026-11-29)
# Owner (print): "the shank frame still breaks too easily: the plates beside the ankle pitch servo are too thin, broke
# again while taking the supports off".  The back plate hung from the box on two 4.5 x 3.85 posts (2 x 17 mm2 across the
# print layers, z -20 .. -2) under a 36 mm bridge (back beam bottom z 7.87) and the box side walls' bottoms were 29 mm
# bridges over the servo pocket: the slicer put supports there and they were pried off against the posts / plates.
# Room read from the model (ankle link + foot swept over every pose that is free now: ankle pitch -81 .. +29.6 with the
# per-roll first contacts at roll -20 .. +20; thigh / hip roll link over the knee sweeps), clearances >= 0.6 to the
# 0.5 mm occupancy voxels, then checked again with the static first-contact sweep:
# * back wall (plate plane x -18.5 .. -14.65) closed from z -20.18 (lower back plate top) up to the beam top 17.87 except the opening the ankle
#   roll servo swings into at ankle pitch +30 (|dy| < 15, z -10.25 .. 6.25, the servo reaches |dy| 13.6, z -9.5 .. 5.5)
#   and its 45 deg roof; the roof would peak above the beam top (the thigh passes 1.9 above it at full knee), so the
#   two halves end in 3 mm tall ends beside a slot |dy| < 6.4 (no bridge at all).
# * back columns behind the plate at |dy| 15 .. 22 (x to -20.1, to -24 between z -24 and -2 where nothing passes),
#   45 deg bottoms and tops; the inner one keeps the old cable window (|dy| 10.4 .. 17.6, z -37.6 .. -24.6) open.
# * inside the box: walls |dy| 17.4 .. 22 from the back plate to the front plate under the side walls, 45 deg roof
#   underside from the plates (z -18.8) up to the side wall bottom (z -4.13): the 29 mm bridges are gone, the front and
#   back plates are tied into a closed box above z -18.8; the side walls' outer 2.7 mm (|dy| 22 .. 24.7) get a 45 deg
#   wedge under them, the front wall's outer corners (same strip, z -20) a 45 deg chamfer.
# * front plate: +2.6 mm outside (x 18.5 -> 21.1, shell inner face 21.5) from z -35.9 (45 deg below, the foot passes
#   lower) up to 9.87; case screws at z -17.3 in d 6 counterbores (head on the old plate face: same screw grip);
#   window and shell screw holes kept.
# * the 0.5 mm groove at the top of the front pocket wall (entry relief strip, z -20) filled (the servo enters below).
SFR_FRONT_X = 21.1          # shell front wall inner face 21.5
SFR_FRONT_Z0 = -35.9        # full thickening from here (45 deg chamfer below, from z -38.5 at the plate face)
SFR_FRONT_EDGE = (18.75, 20.3)      # |dy| of the full thickening; x of the edge strips beyond (shell corner arcs)
SFR_BACK_X, SFR_DEEP_X = -20.1, -24.0
SFR_OPEN = (15.0, -10.25, 6.25)     # back opening half width |dy|, bottom z, side top z
SFR_COL = (15.0, 22.0)              # back column |dy| band
SFR_IN = (17.4, 22.0)               # inner walls |dy| band (servo case |dy| <= 17)
SFR_CB_R = 3.1                      # case screw head counterbore radius (M2.5 pan head up to d 5.0 + 0.4 print; was 3.0);
                                    # the back pair beside the zip-tie tunnel gets the same clearance (print_fill)
SFR_ZSW = -4.13                     # side wall bottom (lower side plates' bottom)


def shank_frame_robust(links):
    out = []
    for side in ("R", "L"):
        s = -1 if side == "R" else 1
        ys = 40.0 * s
        Y = lambda d: ys + s * d                     # d > 0: outer side
        ss = links[f"{side}_shank"]["parts"][f"{side}_shank_frame"]
        rgb = ss[0][2]
        n0 = len(ss)
        zr = lambda x: (min(q[1] for q in x[1][3]), max(q[1] for q in x[1][3]))
        # ---- loops to keep: shell screw holes (front bosses), back case screw holes (back strip z -20.1 .. -13.3)
        boss = [x for x in ss if x[0] == "rprism" and x[1][0] == "x" and abs(x[1][1] - 18.45) < 0.01 and abs(x[1][2] - 21.1) < 0.01]
        strip = [x for x in ss if x[0] == "rprism" and x[1][0] == "x" and abs(x[1][1] + 18.5) < 0.01 and abs(x[1][2] + 14.65) < 0.01
                 and abs(zr(x)[0] + 20.13) < 0.01 and abs(zr(x)[1] + 13.33) < 0.01]
        assert len(boss) == 2 and len(strip) == 1, (side, len(boss), len(strip))
        shell_holes = [l for b in boss for l in b[1][4]]
        back_holes = list(strip[0][1][4])
        # ---- drop the old back neck: strips, posts, back beam, its corner fillets (all inside the new back wall)
        old = lambda x: (x[0] == "rprism" and x[1][0] == "x" and x[1][1] >= -18.51 and x[1][2] <= -14.64
                         and zr(x)[0] >= -20.2 and zr(x)[1] <= 18.0) or \
                        (x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - 7.87) < 0.01 and abs(x[1][2] - 17.87) < 0.01
                         and max(q[0] for q in x[1][3]) <= -11.6)
        dropped = [x for x in ss if old(x)]
        ss[:] = [x for x in ss if not old(x)]
        # ---- front wall bottom corners |dy| 22 .. 24.7 (z -20.13 / -19.63): 45 deg chamfer; relief strip trimmed
        nfc = 0
        for i, x in enumerate(ss):
            a = x[1]
            if x[0] != "rprism" or a[0] != "x" or a[1] < 14.6 or a[2] > 18.6:
                continue
            ysp = [q[0] for q in a[3]]; z0, z1 = zr(x)
            if abs(abs(min(ysp) - ys) - 24.7) < 0.01 and abs(abs(max(ysp) - ys) - 24.7) < 0.01 and abs(z0 + 19.88) < 0.3:
                if z1 - z0 > 2.0:                     # wall: bottom corners -> 45 deg chamfers
                    rt = max(q[2] for q in a[3] if abs(q[1] - z1) < 1e-6)
                    o = [(Y(-24.7), z0 + 2.7, 0.0), (Y(-24.7), z1, rt), (Y(24.7), z1, rt), (Y(24.7), z0 + 2.7, 0.0),
                         (Y(22.0), z0, 0.0), (Y(-22.0), z0, 0.0)]
                    ss[i] = PROFI("x", a[1], a[2], B18._fit_radii(o), a[4], rgb, a[5])
                else:                                 # 0.5 mm relief strip
                    o = rrect(*sorted((Y(22.0), Y(-22.0))), z0, z1, 0.0)
                    ss[i] = PROFI("x", a[1], a[2], o, [], rgb, a[5])
                nfc += 1
            # lower front plate (|dy| <= 22, top z -20.13): square top corners under the chamfer starts
            elif abs(abs(min(ysp) - ys) - 22.0) < 0.01 and abs(abs(max(ysp) - ys) - 22.0) < 0.01 and abs(z1 + 20.13) < 0.01:
                o = [(q[0], q[1], 0.0 if abs(q[1] - z1) < 1e-6 else q[2]) for q in a[3]]
                ss[i] = PROFI("x", a[1], a[2], o, a[4], rgb, a[5])
                nfc += 1
        # lower back plate (x -18.5 .. -14.65, top z -20.13): square top corners, the back wall starts on its top
        for i, x in enumerate(ss):
            a = x[1]
            if x[0] == "rprism" and a[0] == "x" and abs(a[1] + 18.5) < 0.01 and abs(a[2] + 14.65) < 0.01 and abs(zr(x)[1] + 20.13) < 0.01:
                ss[i] = PROFI("x", a[1], a[2], [(q[0], q[1], 0.0 if abs(q[1] + 20.13) < 1e-6 else q[2]) for q in a[3]], a[4], x[2], a[5])
                nfc += 1
        # cable windows (|dy| 10.4 .. 17.6, z -37.63 .. -24.63, 7.2 mm flat top): 45 deg pointed top (no bridge)
        nwin = 0
        for i, x in enumerate(ss):
            a = x[1]
            if x[0] != "rprism" or a[0] != "x" or not a[4]:
                continue
            inn = []
            for l in a[4]:
                us, vs = [q[0] for q in l], [q[1] for q in l]
                if len(l) == 4 and abs(max(vs) + 24.63) < 0.01 and abs(min(vs) + 37.63) < 0.01 and abs(max(us) - min(us) - 7.2) < 0.01:
                    u0, u1, v0, v1 = min(us), max(us), min(vs), max(vs)
                    l = [(u0, v0, 1.0), (u1, v0, 1.0), (u1, v1, 0.0), ((u0 + u1) / 2, v1 + (u1 - u0) / 2, 0.0), (u0, v1, 0.0)]
                    nwin += 1
                inn.append(l)
            ss[i] = PROFI("x", a[1], a[2], a[3], inn, x[2], a[5])
        # front pocket wall groove (x 14.65 .. 15.15, z -20.13 .. -19.63) filled
        ss.append(PROFI("x", 14.65, 15.2, rrect(*sorted((Y(22.0), Y(-22.0))), -20.2, -19.55, 0.0), [], rgb))
        # ---- back wall (plate plane)
        w, zb, zt = SFR_OPEN
        top = 17.87
        wn = w - (top - 3.0 - zt)                    # slot half width where the roof leaves 3 mm
        bw = [(Y(22.0), -20.18, 0.0), (Y(-22.0), -20.18, 0.0), (Y(-22.0), top, 0.0), (Y(-wn), top, 1.0), (Y(-wn), top - 3.0, 0.0),
              (Y(-w), zt, 0.0), (Y(-w), zb, 2.0), (Y(w), zb, 2.0), (Y(w), zt, 0.0), (Y(wn), top - 3.0, 0.0), (Y(wn), top, 1.0),
              (Y(22.0), top, 0.0)]
        ss.append(PROFI("x", -18.5, -14.65, B18._fit_radii(bw), back_holes, rgb))
        # ---- back columns (y prisms, profile (z, x)); the inner one around the cable window
        c0, c1 = SFR_COL
        bx, dx = SFR_BACK_X, SFR_DEEP_X
        prof = lambda zbot: [(zbot, -18.45, 0.0), (zbot + (-18.45 - bx), bx, 0.0), (-24.0, bx, 0.0), (-24.0 + (bx - dx), dx, 0.0),
                             (-6.0, dx, 0.0), (-6.0 + (bx - dx), bx, 0.0), (15.5, bx, 0.0), (15.5 + (-18.45 - bx), -18.45, 0.0)]
        ss.append(PROFI("y", Y(c0), Y(c1), prof(-34.65), [], rgb))                  # outer
        ss.append(PROFI("y", Y(-17.6), Y(-c1), prof(-34.65), [], rgb))              # inner, beside the window
        pB = [(-24.5, -18.45, 0.0), (-24.5 - (dx + 18.45), dx, 0.0), (-6.0, dx, 0.0), (-6.0 + (bx - dx), bx, 0.0),
              (15.5, bx, 0.0), (15.5 + (-18.45 - bx), -18.45, 0.0)]
        ss.append(PROFI("y", Y(-c0), Y(-17.6), pB, [], rgb))                         # inner, above the window
        # ---- inner walls under the side walls (front plate <-> back plate), 45 deg roof underside
        i0, i1 = SFR_IN
        zsw = SFR_ZSW
        zr0 = zsw - 14.7
        ip = [(zr0, -14.7, 0.0), (zsw, 0.0, 0.0), (zr0, 14.7, 0.0), (zsw + 1.0, 14.7, 0.0), (zsw + 1.0, -14.7, 0.0)]
        for g in (1, -1):
            ss.append(PROFI("y", Y(g * i0), Y(g * i1), ip, [], rgb))
            # side wall outer strip |dy| 22 .. 24.7: 45 deg wedge under it (x prism, profile (y, z))
            ss.append(PROFI("x", -18.5, 14.7, [(Y(g * 22.0), zsw - 2.7, 0.0), (Y(g * 24.7), zsw, 0.0), (Y(g * 24.7), zsw + 0.05, 0.0),
                                              (Y(g * 22.0), zsw + 0.05, 0.0)], [], rgb))
            # back inner corner fillets (replace the old 3 x 3 ones under the beam), on the inner walls
            ss.append(PROFI("z", zsw + 0.9, top, [(-14.7, Y(g * 21.25), 0.0), (-11.65, Y(g * 21.25), 0.0), (-14.7, Y(g * 18.2), 0.0)], [], rgb))
        # ---- front plate thickening (x 18.45 .. 21.1), window notch, shell screw holes, case screw counterbores
        fx, fz = SFR_FRONT_X, SFR_FRONT_Z0
        wy0, wy1, wz1 = 10.4, 17.6, -24.63
        # full 2.6 mm where the shell front wall is flat (|dy| <= 18.75); beyond, the shell's inner corner arcs (r 10
        # from |dy| 18.5, x 20.87 at |dy| 22) leave room for x <= 20.3 (>= 0.4 clear)
        fe, fxe = SFR_FRONT_EDGE
        fo = [(Y(fe), fz, 0.0), (Y(-wy0), fz, 0.0), (Y(-wy0), wz1, 0.0), (Y(-(wy0 + wy1) / 2), wz1 + (wy1 - wy0) / 2, 0.0),
              (Y(-wy1), wz1, 0.0), (Y(-wy1), fz, 0.0),
              (Y(-fe), fz, 0.0), (Y(-fe), 9.87, 0.0), (Y(fe), 9.87, 0.0)]
        cb = [_drop(Y(d), -17.3, SFR_CB_R, 1, 16) for d in (6.0, -6.0)]       # 16-gon: free d 6.1
        ss.append(PROFI("x", 18.45, fx, B18._fit_radii(fo), shell_holes + cb, rgb))
        wedge = lambda x1: [(fz - (x1 - 18.45), 18.45, 0.0), (fz + 0.05, x1, 0.0), (fz + 0.05, 18.45, 0.0)]
        for ya, yb in ((Y(fe), Y(-wy0)), (Y(-wy1), Y(-fe))):
            ss.append(PROFI("y", ya, yb, wedge(fx), [], rgb))
        for g in (1, -1):
            ss.append(PROFI("x", 18.45, fxe, rrect(*sorted((Y(g * (fe - 0.05)), Y(g * 22.0))), fz, 9.87, 0.0), [], rgb))
            ss.append(PROFI("y", Y(g * (fe - 0.05)), Y(g * 22.0), wedge(fxe), [], rgb))
        out.append(dict(side=side, dropped=len(dropped), front_corners=nfc, windows=nwin, added=len(ss) - (n0 - len(dropped)),
                        back_open=dict(dy=w, z=(zb, zt), slot_dy=round(wn, 2)), cols=dict(dy=SFR_COL, x=(bx, dx)),
                        inner=dict(dy=SFR_IN, roof_z=(round(zr0, 2), zsw)), front=dict(x=fx, z0=fz, edge=SFR_FRONT_EDGE)))
    return out


# ---------------------------------------------------------------- fill the needless gaps (owner 2026-11-30: "too many
# needless gaps in the design, fill them: the support keeps getting in between").  print_tests/tools/gap_scan.py on the
# fused STLs (rays down from every downward face, solid <= 6 mm below = support trapped there):
# * foot: the block bands (print_robust) start 0.5 into the sole rim top, but inside the rim the sole top is 4 mm lower
#   (rim = decoration): the block hung 0-3.5 mm over that floor (90 mm2).  Filled under each band down to the floor.
# * foot: the 1.5 front layer bridged the driver slot (|dy| < 4) 1.9 above the doubler: filled (the lowest horn screw's
#   counterbore top stays 0.85 below the fill, the driver comes along it from the front).
# * foot: the horn pad (r 10.25) sat in the back ring's 0.4 arc gap (r 10.65) over the pad's own length; the horn disc
#   lives behind the pad's back face only, so the annulus is filled over the pad's length (from the horn face on).
# * ankle bracket: the side plates' back ends stopped 0.3 in front of the back plate (seat gap left since the 0.5
#   strips went): outer plate rejoined over its height, its r 10 back corners filled down to 45 deg (the corners stay
#   inside the back plate's z range and in front of its face); inner plate (no back plate there): its back corners
#   squared over the no_support fill band only.
# * shank / thigh frames: lower side plate's r 3 top corners under the square-cornered upper plate left 0.04 mm slits
#   (layer-plane cracks even after fusing): filled under the upper plate.  The shank's lower side plates' r 3
#   bottom-back corners hung 0-0.55 over the side wall wedge: filled down to a 45 deg chamfer.
# * zip-tie tunnels (3.0 x 1.5, functional): flat 1.7 mm roof -> 45 deg point (wall above 3.0 -> 2.15).
# * round counterbores / driver holes the teardrop pass skipped (circle within 0.05 of the outline, mostly the M2 horn
#   screw counterbores in the horn pads and their 0.5 strips): full teardrop where it fits, else the teardrop opens the
#   outline (notch; the skin above was 0.05-0.4 mm).  Flat caps clipped for >= 0.8 mm walls to the next hole stay.
# Servo case screws (owner 2026-11-30: "the M2.5 screws into the servo sides seem too short"): XL430 side holes d 2.1,
# 3.9 deep; M2.5 x 8 tapping -> stack (head seat to case face, fit gap included) 4.2-5.0 for 3.0-3.8 mm of thread.
# Hip pitch servo side screws in the hip roll U clamp walls stacked 0.4 + 5.85 = 6.25: counterbore d 6.0 from outside
# down to a 4.5 stack (4.1 mm of wall under the head).  Other leg case screws already stack 4.25 (frames, yaw bracket),
# the ankle roll ones go through the spacers (12.75 -> M2.5 x 10, counterbore, below), the hip pitch top pair 3.3
# (M2.5 x 6 left 2.7 of thread; a boss for M2.5 x 8 puts the heads into the hip roll servo from hip roll -7 deg):
# spot face d 6.2 x 0.5 on the head side -> 2.78, M2.5 x 6: 3.22 of thread (HIP_TOP_SPOT).
# Shank frame, ankle pitch servo back pair (|dy| 6, head on the back plate face): the zip-tie tunnel side faces were
# 2.7 / 2.8 from the screw axis -> skins of the tunnel cut back to SFR_CB_R + FILL_OV over the head's z band.
# Ankle roll servo side screws (owner 2026-12-01: only screws up to 10 mm at hand): 0.35 gap + 8.4 spacer + 4 plate =
# 12.75 -> counterbore d 6.2 (ANK_CB_R; pan head up to d 5.0, holes print up to 0.4 small) from outside down to a 6.6
# stack (M2.5 x 10: 3.4 thread, 3.0-3.8 at +-0.4).  The bore needs ANK_CB_WALL around it: the spacers' outer part
# (case + 5.6 .. plate) is replaced by a boss (the old outline + the bore offset by the wall: 45 deg V behind the back
# hole, flat front ahead of the front bore tip, 45 deg front corners: the shank
# frame passes the upper boss's front bottom at ankle pitch +25..30; there the boss front stays at the old x -41 and
# the front bore opens through it over its 2.25 mm in the spacer: wall < ANK_CB_WALL, reported) and
# the upper ears get a bump (top / front chamfer) in the plate band; the spacers' inner 5.15 mm next to the case
# (cable route, case cable slots, entry relief strips) and the ear tops the pillars / no_support column stop at stay.
SCREW_STACK = 4.5           # head seat -> case face after a counterbore
SCREW_STACK_MAX = 5.0       # M2.5 x 8: thread 8 - stack must stay <= 3.8 (hole 3.9 deep)
SCREW_CB_R = 3.0            # counterbore d 6.0 (M2.5 pan head up to d 5.0, holes print up to 0.4 small; was 2.8;
                            # 3.1 left 2.34 of clamp wall at holes 3 / 13)
HIP_TOP_SPOT = (3.1, 0.5)   # hip pitch servo top pair (holes 7, 10): spot face r / depth on the U plate's head side
ANK_SCREW_STACK = 6.6       # ankle roll side screws, M2.5 x 10: thread 10 - 6.6 = 3.4 (3.0-3.8 at +-0.4)
ANK_CB_R = 3.1              # their counterbore d 6.2 (pan head up to d 5.0 + 0.4 print shrink + gap)
ANK_CB_WALL = 2.4           # wall around the ankle counterbores (bore teardrop -> boss / ear outline)
ANK_BOSS_UNDER = 1.0        # boss reaches this far below the counterbore floor (toward the case)
FILL_OV = 0.05              # overlap of a fill into the solids it joins


def _seg_cross(p, q, a, b):
    """(t, s) of the crossing of segments pq and ab, or None"""
    d1, d2 = q - p, b - a
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-12:
        return None
    w = a - p
    t = (w[0] * d2[1] - w[1] * d2[0]) / den; s_ = (w[0] * d1[1] - w[1] * d1[0]) / den
    return (t, s_) if 0.0 <= t < 1.0 and 0.0 <= s_ < 1.0 else None


def _notch(O, T):
    """outline polygon O minus the loop T when T bites one stretch of O (two crossings); None otherwise"""
    from matplotlib.path import Path
    O, T = np.asarray(O, float)[:, :2], np.asarray(T, float)[:, :2]
    hits = []
    for i in range(len(O)):
        for j in range(len(T)):
            c = _seg_cross(O[i], O[(i + 1) % len(O)], T[j], T[(j + 1) % len(T)])
            if c:
                hits.append((i + c[0], j, O[i] + c[0] * (O[(i + 1) % len(O)] - O[i])))
    if len(hits) != 2:
        return None
    hits.sort(key=lambda h: h[0])
    (ta, ja, A), (tb, jb, B) = hits
    PT, PO = Path(T), Path(O)
    mid = O[int(ta) + 1] if int(ta) != int(tb) else (A + B) / 2
    (te, je, E), (tx, jx, Xp) = ((ta, ja, A), (tb, jb, B)) if PT.contains_point(mid) else ((tb, jb, B), (ta, ja, A))
    n, m = len(O), len(T)
    i, keep = (int(tx) + 1) % n, []
    while True:                                   # outline vertices outside T: from the exit round to the entry
        keep.append(O[i])
        if i == int(te) % n:
            break
        i = (i + 1) % n
    fwd = [T[(je + 1 + k) % m] for k in range((jx - je) % m)]
    bwd = [T[(je - k) % m] for k in range((je - jx) % m)]
    path = next((p_ for p_ in (fwd, bwd) if all(PO.contains_point(v) for v in p_)), None)
    if path is None:
        return None
    return [Xp] + keep + [E] + path


def _open_drops(ss, up):
    """round horizontal holes / round inner loops left by _teardrops -> full teardrop (inside the outline, >= 0.05 to
    it, the other holes no nearer than DROP_LIG or than the round hole was) or, where the point leaves the outline,
    the teardrop notched into the outline; returns [(solid, centre, r, 'drop' | 'notch' | 'round')]"""
    from matplotlib.path import Path
    ku, sg = "xyz".index(up[1]), (1 if up[0] == "+" else -1)
    log = []
    for i, x in enumerate(ss):
        if x[0] != "rprism" or x[1][0] == up[1]:
            continue
        axn, a0, a1, outer, inn, holes = x[1]
        iu, iv = UVI[axn]
        swap = ku == iu
        kk = 0 if swap else 1                                   # loop coordinate pointing up in print
        cand, inn2 = [(h, None) for h in holes], []
        for l in inn:
            P = np.asarray([q[:2] for q in l], float)
            o, w = P[:, 1 - kk], P[:, kk] * sg
            r = (o.max() - o.min()) / 2; vc = w.min() + r
            if len(l) >= 8 and np.median(np.abs(np.hypot(o - (o.max() + o.min()) / 2, w - vc) - r)) < 0.1 * r \
                    and w.max() - vc < 1.1 * r:
                cu_, cv_ = ((vc * sg, (o.max() + o.min()) / 2) if swap else ((o.max() + o.min()) / 2, vc * sg))
                # _drop vertices sit on the circle but miss 0 / 180 deg: the half width is r cos 15 (9) deg
                dv = np.hypot(o - (o.max() + o.min()) / 2, w - vc)
                cand.append(((cu_, cv_, float(np.median(dv[dv < 1.15 * r]))), l))
            else:
                inn2.append(l)
        if not cand:
            continue
        keep, new_inn, out_ = [], list(inn2), list(outer)
        for h, l in cand:
            cu, cv, r = h
            others_h = [g for g, _ in cand if g is not h] + keep
            others_l = new_inn
            t = np.linspace(0, 2 * math.pi, 36, endpoint=False)
            circ = np.c_[cu + r * np.cos(t), cv + r * np.sin(t)]
            def clear(Q):
                for g in others_h:
                    dq = (np.hypot(Q[:, 0] - g[0], Q[:, 1] - g[1]) - g[2]).min()
                    if dq < min(DROP_LIG, (np.hypot(circ[:, 0] - g[0], circ[:, 1] - g[1]) - g[2]).min()) - 1e-6:
                        return False
                for L in others_l:
                    L = np.asarray([q[:2] for q in build4.sample(L)], float)
                    if _loop_dist(Q, L) < min(DROP_LIG, _loop_dist(circ, L)) - 1e-6 or Path(L).contains_points(Q).any():
                        return False
                return True
            O = np.asarray(build4.sample(out_), float)[:, :2]
            kind = "round"
            hmax = r * math.sqrt(2)
            for hh in [hmax] + list(np.arange(hmax - 0.1, r - 1e-6, -0.1)):
                T = _drop_cap(cu, cv, r, sg, None if hh >= hmax else hh, swap, 16 if r > 3.0 else 10)
                Pd = np.asarray([q[:2] for q in T], float)
                dense = np.concatenate([np.linspace(Pd[j], Pd[(j + 1) % len(Pd)], 6, endpoint=False) for j in range(len(Pd))])
                if not clear(dense):
                    continue
                if Path(O).contains_points(dense).all() and _loop_dist(dense, O) >= 0.05:
                    new_inn.append(T); kind = "drop" if hh >= hmax else f"flat {hh:.2f}"
                    break
                lift = (Pd[:, kk] * sg) - (cv if not swap else cu) * sg
                outside = ~Path(O).contains_points(Pd)
                N = _notch(O, T) if hh >= hmax and outside.any() and (lift[outside] > 0.7 * r).all() else None
                if N is not None:
                    out_ = [(float(p[0]), float(p[1]), 0.0) for p in N]; kind = "notch"
                    break
            if kind == "round":
                (keep.append(h) if l is None else new_inn.append(l))
            log.append((i, (round(cu, 2), round(cv, 2)), round(r, 2), kind))
        ns = PROFI(axn, a0, a1, out_, new_inn, x[2], keep)
        bad = build4.check_profile(ns)[1]
        assert not bad, (axn, a0, a1, bad)
        ss[i] = ns
    return log


def _split_axial(x, c):
    """rprism -> (part below c, part above c) along its axis"""
    axn, a0, a1, outer, inn, holes = x[1]
    return PROFI(axn, a0, c, outer, inn, x[2], holes), PROFI(axn, c, a1, outer, inn, x[2], holes)


def _screw_cb(ss, up, k, sgn, cuv, floor, top, r):
    """counterbore (teardrop pointing up in print `up`) of radius r about (u, v) = cuv on axis k, from the outer face
    `top` (outside) down to `floor` in every prism along k that covers it: the solid is split at the floor (the outer
    piece reaches FILL_OV past it); coaxial smaller loops / holes in the outer piece go"""
    axn = "xyz"[k]; iu, iv = UVI[axn]
    ku, sg = "xyz".index(up[1]), (1 if up[0] == "+" else -1)
    cu, cv = cuv
    lo_, hi_ = sorted((floor, top))
    n = 0
    for i in range(len(ss)):
        x = ss[i]
        if x[0] != "rprism":
            continue
        a = x[1]
        if a[0] != axn:
            bb = build4.aabb(build4.sampled(x))
            box = [None] * 3; box[k] = (lo_, hi_); box[iu] = (cu - r, cu + r); box[iv] = (cv - r, cv + r)
            assert any(bb[j][1] <= box[j][0] + 1e-6 or bb[j][0] >= box[j][1] - 1e-6 for j in range(3)), ("counterbore meets", a[:3])
            continue
        if a[2] <= lo_ + 1e-6 or a[1] >= hi_ - 1e-6 or not _inside_loop(x, cu, cv, 0.1):
            continue
        cut = lambda y: (y[0], (y[1][0], y[1][1], y[1][2], y[1][3],
                                [l for l in y[1][4] if not (max(math.hypot(q[0] - cu, q[1] - cv) for q in l) < 1.5 * r)]
                                + [_drop_cap(cu, cv, r, sg, None, ku == iu, 16)],
                                [h for h in y[1][5] if math.hypot(h[0] - cu, h[1] - cv) > 0.05]), y[2])
        if sgn > 0:                 # outside toward +k: [floor - ov, a1] gets the bore
            inner = _split_axial(x, floor)[0] if a[1] < floor else None
            outer_ = cut(_split_axial(x, max(a[1], floor - FILL_OV))[1])
        else:
            inner = _split_axial(x, floor)[1] if a[2] > floor else None
            outer_ = cut(_split_axial(x, min(a[2], floor + FILL_OV))[0])
        assert not build4.check_profile(outer_)[1], build4.check_profile(outer_)[1]
        ss[i] = outer_
        if inner is not None:
            ss.append(inner)
        n += 1
    return n


def _shank_screw_relief(links, frames, side):
    """ankle pitch servo case screws in the shank frame: y prisms (zip-tie tunnel) whose side face comes nearer than
    SFR_CB_R to a screw axis on the head side lose a skin there (profile without the head's z band)"""
    sf = links[f"{side}_shank"]["parts"][f"{side}_shank_frame"]
    fr = frames[f"{side}_ankle_pitch_servo_XC430"]
    r, log = SFR_CB_R, []
    for hn in range(1, 15):
        p, nrm = X.HOLES[hn - 1]; pw, nw = X.to_world(fr, p, nrm)
        if abs(nw[0]) < 0.9:
            continue
        sg = 1 if nw[0] > 0 else -1
        plate = [x for x in sf if x[0] == "rprism" and x[1][0] == "x" and _inside_loop(x, pw[1], pw[2], 0.1)
                 and (x[1][1] + x[1][2] - 2 * pw[0]) * sg > 0]
        if not plate:
            continue
        seat = max(x[1][2] for x in plate) if sg > 0 else min(x[1][1] for x in plate)
        hx0, hx1 = sorted((seat, seat + sg * 12.0))                    # head / driver side of the plate
        for i in range(len(sf)):
            x = sf[i]
            if x[0] != "rprism" or x[1][0] != "y":
                continue
            bb = build4.aabb(build4.sampled(x))
            y0, y1 = x[1][1], x[1][2]
            d = min(abs(y0 - pw[1]), abs(y1 - pw[1]))
            if y0 <= pw[1] <= y1 or d >= r or bb[2][1] <= pw[2] - r or bb[2][0] >= pw[2] + r \
                    or bb[0][1] <= hx0 or bb[0][0] >= hx1:
                continue
            wz = math.sqrt(r * r - d * d) + 0.1
            th = r + FILL_OV - d
            near_lo = abs(y0 - pw[1]) < abs(y1 - pw[1])
            ys_ = y0 + th if near_lo else y1 - th
            a = x[1]
            core = PROFI("y", ys_, y1, a[3], a[4], x[2], a[5]) if near_lo else PROFI("y", y0, ys_, a[3], a[4], x[2], a[5])
            P = [tuple(q) for q in np.asarray(build4.sample(a[3]))[:, :2]]
            parts = [B18._clip(P, 1.0, 0.0, pw[2] - wz), B18._clip(P, -1.0, 0.0, -(pw[2] + wz))]
            sk0, sk1 = (y0, ys_ + FILL_OV) if near_lo else (ys_ - FILL_OV, y1)
            sf[i] = core
            for pp in parts:
                if len(pp) < 3:
                    continue
                zs_ = [q[0] for q in pp]
                outl, inn = [(u, v, 0.0) for u, v in pp], []
                for l in a[4]:                          # tie slot: kept inside, or opened through the cut edge
                    if all(min(zs_) + 0.05 < q[0] < max(zs_) - 0.05 for q in l):
                        inn.append(l)
                    elif any(min(zs_) < q[0] < max(zs_) for q in l):
                        nb = _notch(outl, l)
                        assert nb is not None, ("tunnel slot", side, hn)
                        outl = [(float(q[0]), float(q[1]), 0.0) for q in nb]
                sf.append(PROFI("y", sk0, sk1, outl, inn, x[2]))
            log.append(dict(side=side, hole=hn, axis_to_face=round(d, 2), skin=round(th, 2), z_band=round(wz, 2), y=(round(y0, 2), round(y1, 2))))
    return log


def _ankle_screw_cb(links, frames, side, i_s):
    """ankle roll servo side case screws (2 rows x 2 holes x 2 plates): stack measured, spacers' outer part -> boss,
    upper ears -> bump, counterbore ANK_CB_R from the plate's outer face down to ANK_SCREW_STACK (print_fill)"""
    from matplotlib.path import Path
    ab = links[f"{side}_ankle_link"]["parts"][f"{side}_ankle_bracket"]; rgb = ab[0][2]
    fr = frames[f"{side}_ankle_roll_servo_XM430"]
    lr = LOG["print_robust"]["bracket"][i_s]
    hr, ro, q2 = B19.CASE_HOLE_D / 2, ANK_CB_R + ANK_CB_WALL, math.sqrt(2)
    groups = {}
    for hn in range(1, 15):
        p, nrm = X.HOLES[hn - 1]; pw, nw = X.to_world(fr, p, nrm)
        if abs(nw[1]) > 0.9:
            groups.setdefault((round(float(pw[2]), 3), 1 if nw[1] > 0 else -1), []).append((hn, pw))
    yp = lambda x: x[0] == "rprism" and x[1][0] == "y"
    log, todo = [], []
    for (hz, sgn), hs in sorted(groups.items()):
        hs.sort(key=lambda h: h[1][0])
        (_, pb), (_, pf) = hs[0], hs[-1]
        xb, xf, yc = float(pb[0]), float(pf[0]), float(pb[1])           # back / front hole x, case face y
        cov = [x for x in ab if yp(x) and _inside_loop(x, hz, xb, 0.1) and (x[1][1] + x[1][2] - 2 * yc) * sgn > 0]
        top = max(x[1][2] for x in cov) if sgn > 0 else min(x[1][1] for x in cov)
        pl = next(x for x in cov if abs(x[1][2] - x[1][1] - 4.0) < 0.01)            # side plate (lower row) / ear (upper)
        near = pl[1][1] if sgn > 0 else pl[1][2]
        y_b = yc + sgn * (ANK_SCREW_STACK - ANK_BOSS_UNDER)                     # boss: from here to the plate
        lo_g, hi_g = sorted((yc, near + sgn * 0.55))
        old = [i for i, x in enumerate(ab) if yp(x) and lo_g - 1e-6 <= x[1][1] and x[1][2] <= hi_g + 1e-6
               and all(abs(q[0] - hz) <= ro + 1e-6 for q in x[1][3]) and min(q[1] for q in x[1][3]) <= xf + 6.0 and max(q[1] for q in x[1][3]) >= xb - 15.0]
        V = np.array([q[:2] for i in old for q in ab[i][1][3]])
        xv = xb - ro * q2                                                       # V tip behind the back hole
        xF = xf + ANK_CB_R * q2 + ANK_CB_WALL                                 # flat front ahead of the bore tip
        upper = abs(hz - lr["hole_z"]) < 0.05
        # upper row: the shank frame passes just ahead of the old spacer front (x -41) between case and plate at ankle
        # pitch +27.6..29.6 -> boss front stays there and the front bore opens through it (notch, open toward +x = up in
        # print) over the bore depth in the spacer; the head seat (floor) and the ear's wall are whole
        xB = min(xF, float(V[:, 1].max())) if upper else xF
        c = max(xf + hz + (ANK_CB_R + ANK_CB_WALL) * q2, float((V[:, 0] + V[:, 1]).max()))   # front top: z + x <= c
        cl = max(xf - hz + (ANK_CB_R + ANK_CB_WALL) * q2, float((V[:, 1] - V[:, 0]).max()))  # front bottom: x - z <= cl
        xm, h = float(V[:, 1].min()), float(np.abs(V[:, 0] - hz).max())
        back = ([(hz - h, xm), (hz + h, xm), (hz + h, xv + h)] if xm < xv - 1e-6 else [(hz, xv)])
        poly = back + [(hz + ro, xv + ro), (hz + ro, c - hz - ro), (c - xB, xB), (xB - cl, xB), (hz - ro, cl + hz - ro), (hz - ro, xv + ro)] \
            + ([(hz - h, xv + h)] if xm < xv - 1e-6 else [])
        P = Path(np.array(poly))
        for i in old:                                   # the old pieces lie inside the boss: keep their case side only
            S = np.asarray(build4.sample(ab[i][1][3]))[:, :2]
            assert all(P.contains_point(s_) or _loop_dist(s_[None], poly) < 0.02 for s_ in S), ("boss misses", ab[i][1][:3])
            ab[i] = _split_axial(ab[i], y_b + FILL_OV)[0] if sgn > 0 else _split_axial(ab[i], y_b - FILL_OV)[1]
        b0, b1 = sorted((y_b, near + sgn * FILL_OV))
        loop = [(u, v, 0.0) for u, v in poly]
        if xB < xF - 1e-6:                              # under the floor whole, above it notched by the front bore
            fl = yc + sgn * ANK_SCREW_STACK
            nb = _notch(loop, _drop_cap(hz, xf, ANK_CB_R, 1, None, False, 16))
            assert nb is not None
            ab.append(PROFI("y", *sorted((y_b, fl)), loop, [_drop_cap(hz, hx, hr, 1) for hx in (xb, xf)], rgb))
            ab.append(PROFI("y", *sorted((fl - sgn * FILL_OV, near + sgn * FILL_OV)), [(float(q[0]), float(q[1]), 0.0) for q in nb],
                            [_drop_cap(hz, xb, hr, 1)], rgb))
        else:
            ab.append(PROFI("y", b0, b1, loop, [_drop_cap(hz, hx, hr, 1) for hx in (xb, xf)], rgb))
        rec = dict(side=side, z=hz, out=sgn, case_y=round(yc, 2), holes=[hn for hn, _ in hs], boss_y=(round(b0, 2), round(b1, 2)),
                   boss=[(round(u, 2), round(v, 2)) for u, v in poly], replaced=len(old), front_notch=bool(xB < xF - 1e-6))
        if upper:                                       # upper row: ear bump above the ear top and ahead of its chamfer
            z_top = lr["ear"][1]
            assert abs(max(q[0] for q in pl[1][3]) - z_top) < 0.01
            c_ear = z_top + max(q[1] for q in pl[1][3] if abs(q[0] - z_top) < 1e-6)
            ce = c_ear - FILL_OV * q2
            assert c - xF > ce - xF > lr["plate_top"] and ce - z_top + FILL_OV > xv + z_top - FILL_OV - hz
            bump = [(z_top - FILL_OV, xv + z_top - FILL_OV - hz), (hz + ro, xv + ro), (hz + ro, c - hz - ro), (c - xF, xF),
                    (ce - xF, xF), (z_top - FILL_OV, ce - z_top + FILL_OV)]
            ab.append(PROFI("y", pl[1][1], pl[1][2], [(u, v, 0.0) for u, v in bump], [], rgb))
            rec["ear_bump"] = [(round(u, 2), round(v, 2)) for u, v in bump]
        for hn, pw in hs:
            todo.append((dict(hole=hn, stack=round(abs(top - yc), 2)), sgn, (hz, float(pw[0])), yc + sgn * ANK_SCREW_STACK, top))
        log.append(rec)
    for r_, sgn, cuv, floor, top in todo:               # after every boss: one counterbore through all of them
        # the ankle_back ties (z prisms, front face x -60) reach 0.1 into the back bores: front face back to the bore
        x0 = cuv[1] - ANK_CB_R; ylo, yhi = sorted((floor, top))
        for i, x in enumerate(ab):
            if x[0] != "rprism" or x[1][0] != "z":
                continue
            bb = build4.aabb(build4.sampled(x))
            if bb[0][1] > x0 and bb[0][0] < x0 and bb[1][1] > ylo and bb[1][0] < yhi and bb[2][1] > cuv[0] - ANK_CB_R and bb[2][0] < cuv[0] + ANK_CB_R:
                assert bb[0][1] - x0 < 0.3, ("ankle counterbore meets", x[1][:3])
                a = x[1]; xmx = max(q[0] for q in a[3])
                ab[i] = PROFI("z", a[1], a[2], [((x0 - 0.01) if abs(q[0] - xmx) < 1e-6 else q[0], q[1], q[2]) for q in a[3]], a[4], x[2], a[5])
                r_["tie_front"] = (round(xmx, 2), round(x0 - 0.01, 2))
        r_["solids"] = _screw_cb(ab, FORCE["ankle_bracket"], 1, sgn, cuv, floor, top, ANK_CB_R)
        r_.update(side=side, stack_after=ANK_SCREW_STACK, thread=round(10.0 - ANK_SCREW_STACK, 2))
        log.append(r_)
    return log


def print_fill(links, joints):
    J = {j["name"]: j for j in joints}
    out = dict(foot=[], ankle=[], slits=[], tunnels=[], screws=[], drops={}, ankle_screws=[])
    frames = X.servo_frames(links)
    for i_s, side in enumerate(("R", "L")):
        s = -1 if side == "R" else 1
        ys = 40.0 * s
        za = J[f"{side}_ankle_pitch"]["point_mm"][2]
        rx = lambda x: x[0] == "rprism"
        uvr = lambda x, j: [q[j] for q in x[1][3]]
        # ---- foot
        so = links[f"{side}_foot"]["parts"][f"{side}_foot_sole"]; rgb = so[0][2]
        rec = dict(side=side)
        z0 = LOG["print_robust"]["foot"][i_s]["bands"][0]["z"][0]                 # band bottoms (sole rim top - 0.5)
        rim = next(x for x in so if rx(x) and x[1][0] == "z" and x[1][4] and abs(x[1][2] - (z0 + 0.5)) < 1e-6)
        floor = rim[1][1]
        fills = []
        for x in [x for x in so if rx(x) and x[1][0] == "y" and abs(min(uvr(x, 0)) - z0) < 1e-6]:
            vs = [q[1] for q in x[1][3] if abs(q[0] - z0) < 1e-6]
            xb_, xf_ = min(vs), max(vs)
            so.append(PROFI("y", x[1][1], x[1][2], rrect(floor - FILL_OV, z0 + FILL_OV, xb_, xf_, 0.0), [], rgb))
            fills.append((round(x[1][1] - ys, 2), round(x[1][2] - ys, 2), round(xf_, 2)))
        rec["under_block"] = dict(z=(round(floor, 2), round(z0, 2)), bands=fills)
        lay = next(x for x in so if rx(x) and x[1][0] == "x" and abs(x[1][2] - x[1][1] - 1.55) < 0.01
                   and abs(min(uvr(x, 1)) - (za - 3.0)) < 0.01)
        dbl = next(x for x in so if rx(x) and x[1][0] == "x" and abs(x[1][1] - lay[1][1]) < 0.01 and abs(max(uvr(x, 1)) - (za - 4.9)) < 0.01)
        zt8 = max(uvr(dbl, 1))
        assert za - 8.0 + CB_D / 2 < zt8 - FILL_OV - 0.5             # lowest horn screw counterbore stays open below
        slot = rrect(ys - FOOT_SLOT - FILL_OV, ys + FOOT_SLOT + FILL_OV, zt8 - FILL_OV, za - 3.0 + FILL_OV, 0.0)
        # the lowest horn screw's counterbore teardrop (opened through the doubler top below) keeps its point in here
        nb = _notch(build4.sample(slot), _drop_cap(ys, za - 8.0, CB_D / 2, 1, None, False, 10))
        so.append(PROFI("x", lay[1][1], lay[1][2], slot if nb is None else [(float(p[0]), float(p[1]), 0.0) for p in nb], [], rgb))
        rec["slot"] = dict(x=(lay[1][1], lay[1][2]), z=(round(zt8, 2), round(za - 3.0, 2)))
        pads = [x for x in so if rx(x) and x[1][0] == "x" and abs(max(q[2] for q in x[1][3]) - PAD_R) < 1e-6
                and abs(min(uvr(x, 0)) - (ys - PAD_R)) < 0.01]
        x_pb = min(x[1][1] for x in pads)
        ring = next(x for x in so if rx(x) and x[1][0] == "x" and len(x[1][3]) > 20 and x[1][1] < x_pb)
        rr = 10.25 + FIT_GAP
        ta = math.degrees(math.asin((3.0 - 0.02) / (rr + FILL_OV)))
        so.append(PROFI("x", x_pb, ring[1][2], annulus_sector(ys, za, PAD_R - FILL_OV, rr + FILL_OV, -180.0 - ta, ta), [], rgb))
        rec["pad_ring"] = dict(x=(round(x_pb, 2), round(ring[1][2], 2)), r=(PAD_R, rr))
        out["foot"].append(rec)
        # ---- ankle bracket
        ab = links[f"{side}_ankle_link"]["parts"][f"{side}_ankle_bracket"]; rgb = ab[0][2]
        a1b = LOG["ankle_back"][i_s]["pocket_x"][3]
        bp = next(x for x in ab if rx(x) and x[1][0] == "x" and abs(x[1][2] - a1b) < 0.01 and len(x[1][3]) > 8)
        plates = [x for x in ab if rx(x) and x[1][0] == "y" and abs(x[1][2] - x[1][1] - 4.0) < 0.01
                  and min(uvr(x, 1)) < -60 and max(uvr(x, 1)) > 10]
        rec = dict(side=side)
        for pl in plates:
            y0, y1 = pl[1][1], pl[1][2]
            x_end = min(uvr(pl, 1)); zp0, zp1 = min(uvr(pl, 0)), max(uvr(pl, 0))
            rc = max(q[2] for q in pl[1][3] if abs(q[1] - x_end) < 1e-6)
            xc = x_end + rc
            if ((y0 + y1) / 2 - ys) * s > 0:                        # outer: the back plate is behind it
                assert abs(min(uvr(bp, 1)) - zp0) < 0.01 and abs(max(uvr(bp, 1)) - zp1) < 0.01
                xbk = a1b - FILL_OV
                ab.append(PROFI("y", y0, y1, rrect(zp0, zp1, xbk, x_end + FILL_OV, 0.0), [], rgb))
                d = rc / math.sqrt(2); xt = xc - d; u = xt - xbk
                zb, zt_ = zp0 + rc - d, zp1 - rc + d                # 45 deg tangent points of the corner arcs
                ab.append(PROFI("y", y0, y1, [(zb, xt, 0.0), (zb + u, xbk, 0.0), (zt_ - u, xbk, 0.0), (zt_, xt, 0.0),
                                              (zt_ - 2.0, xt + 2.0, 0.0), (zb + 2.0, xt + 2.0, 0.0)], [], rgb))
                rec["outer"] = dict(x=(round(xbk, 2), round(x_end, 2)), corner45=(round(zb + u, 2), round(zt_ - u, 2)), x45=round(xt, 2))
            else:                                                   # inner: over the no_support fill band
                zf = LOG["no_support"][i_s]["fill"]["z"]
                dz = max(abs(zf[0] - (zp0 + rc)), abs(zf[1] - (zp1 - rc)))
                assert x_end + 2.0 > xc - math.sqrt(rc ** 2 - dz ** 2)
                ab.append(PROFI("y", y0, y1, rrect(zf[0], zf[1], x_end, x_end + 2.0, 0.0), [], rgb))
                rec["inner"] = dict(z=zf, x=(round(x_end, 2), round(x_end + 2.0, 2)))
        out["ankle"].append(rec)
        # ---- frames: slits under square upper plate corners; tunnel roofs
        for seg in ("thigh", "shank"):
            fr_ = links[f"{side}_{seg}"]["parts"][f"{side}_{seg}_frame"]; rgb = fr_[0][2]
            ys_ = [x for x in fr_ if rx(x) and x[1][0] == "y"]
            nsl = 0
            for U in ys_:
                for L in ys_:
                    if U is L or abs(U[1][1] - L[1][1]) > 1e-6 or abs(U[1][2] - L[1][2]) > 1e-6:
                        continue
                    zj = min(uvr(U, 0))
                    if abs(max(uvr(L, 0)) - zj) > 1e-6:
                        continue
                    for g in (1, -1):
                        vu = max(uvr(U, 1)) if g > 0 else min(uvr(U, 1)); vl = max(uvr(L, 1)) if g > 0 else min(uvr(L, 1))
                        rcl = next((q[2] for q in L[1][3] if abs(q[0] - zj) < 1e-6 and abs(q[1] - vl) < 1e-6), 0.0)
                        ru = next((q[2] for q in U[1][3] if abs(q[0] - zj) < 1e-6 and abs(q[1] - vu) < 1e-6), None)
                        if rcl > 0 and ru == 0 and 0 < g * (vl - vu) < rcl:
                            fr_.append(PROFI("y", U[1][1], U[1][2], rrect(zj - 1.0, zj + FILL_OV, *sorted((vl - g * rcl, vu)), 0.0), [], rgb))
                            nsl += 1
            dn = 1 if FORCE[f"{seg}_frame"] == "+z" else -1
            # lower side plates' r 3 bottom-back corners over the side wall wedge (shank_frame_robust): 45 deg fill
            ncf = 0
            for x in (ys_ if seg == "shank" else []):
                if abs(x[1][2] - x[1][1] - 3.5) > 1e-6 or abs(min(uvr(x, 0)) - SFR_ZSW) > 0.01:
                    continue
                zm, xm = min(uvr(x, 0)), min(uvr(x, 1))
                rc = next((q[2] for q in x[1][3] if abs(q[0] - zm) < 1e-6 and abs(q[1] - xm) < 1e-6), 0.0)
                if rc <= 0:
                    continue
                zc, xc = zm + rc, xm + rc; tz, tx = zc - rc / math.sqrt(2), xc - rc / math.sqrt(2)
                fr_.append(PROFI("y", x[1][1], x[1][2], [(tz + (tx - xm), xm, 0.0), (zc, xm, 0.0), (zc, xc, 0.0), (zm, xc, 0.0),
                                                       (zm, tx + (tz - zm), 0.0)], [], rgb))
                ncf += 1
            nt = 0
            for i, x in enumerate(fr_):
                a = x[1]
                if rx(x) and a[0] == "y" and abs(a[1] - (ys - 3.3)) < 1e-6 and abs(a[2] - (ys + 3.2)) < 1e-6 and len(a[4]) == 1 and len(a[4][0]) == 4:
                    l = a[4][0]; us, vs = [q[0] for q in l], [q[1] for q in l]
                    zc, v0, v1 = (min(us) + max(us)) / 2, min(vs), max(vs); hu = (max(us) - min(us)) / 2
                    lp = [(zc - dn * hu, v0, 0.3), (zc - dn * hu, v1, 0.3), (zc + dn * hu, v1, 0.0),
                          (zc + dn * (hu + (v1 - v0) / 2), (v0 + v1) / 2, 0.0), (zc + dn * hu, v0, 0.0)]
                    fr_[i] = PROFI("y", a[1], a[2], a[3], [lp], x[2], a[5])
                    nt += 1
            out["slits"].append(dict(part=f"{side}_{seg}_frame", fills=nsl, corners45=ncf))
            out["tunnels"].append(dict(part=f"{side}_{seg}_frame", roofs=nt))
        # ---- hip pitch servo case screws in the hip roll U: stack -> counterbore
        ub = links[f"{side}_hip_roll_link"]["parts"][f"{side}_hip_roll_bracket"]
        fr = frames[f"{side}_hip_pitch_servo_XM430"]
        todo = []
        for hn in range(1, 15):
            p, nrm = X.HOLES[hn - 1]; pw, nw = X.to_world(fr, p, nrm)
            k = int(np.argmax(np.abs(nw))); sgn = 1 if nw[k] > 0 else -1; axn = "xyz"[k]; iu, iv = UVI[axn]
            walls = [x for x in ub if rx(x) and x[1][0] == axn and _inside_loop(x, pw[iu], pw[iv], 0.1)
                     and 0.0 < (x[1][1] - pw[k] if sgn > 0 else pw[k] - x[1][2]) < 1.0]
            if not walls:
                continue
            w = walls[0][1]
            gap = w[1] - pw[k] if sgn > 0 else pw[k] - w[2]
            top = w[2] if sgn > 0 else w[1]
            stack = abs(top - pw[k])
            r_ = dict(servo=f"{side}_hip_pitch", hole=hn, gap=round(gap, 2), stack=round(stack, 2))
            if stack > SCREW_STACK_MAX + 1e-6:
                todo.append((r_, k, sgn, (pw[iu], pw[iv]), pw[k] + sgn * SCREW_STACK, top))
            out["screws"].append(r_)
        for r_, k, sgn, cuv, floor, top in todo:          # after measuring: a split wall would read short
            r_["solids"] = _screw_cb(ub, FORCE["hip_roll_bracket"], k, sgn, cuv, floor, top, SCREW_CB_R)
            r_["stack_after"] = SCREW_STACK
        # ---- hip pitch servo top pair: spot face on the head side (stack 3.28 -> 2.78, M2.5 x 6)
        spots = {}
        for hn in (7, 10):
            p, nrm = X.HOLES[hn - 1]; pw, nw = X.to_world(fr, p, nrm)
            k = int(np.argmax(np.abs(nw))); sgn = 1 if nw[k] > 0 else -1; axn = "xyz"[k]; iu, iv = UVI[axn]
            i = next(i for i, x in enumerate(ub) if rx(x) and x[1][0] == axn and _inside_loop(x, pw[iu], pw[iv], 0.1)
                     and 0.0 < (x[1][1] - pw[k] if sgn > 0 else pw[k] - x[1][2]) < 1.0)
            spots.setdefault(i, []).append((hn, pw, k, sgn, iu, iv))
        for i, hs in spots.items():                     # both holes sit in the one plate: one split
            w = ub[i]; _, pw, k, sgn, iu, iv = hs[0]
            top = w[1][2] if sgn > 0 else w[1][1]
            floor = top - sgn * HIP_TOP_SPOT[1]
            lo_, hi_ = _split_axial(w, floor) if sgn > 0 else _split_axial(w, floor)[::-1]
            a = hi_[1]                                  # head side piece: the holes -> the spot faces
            cs = [(q[iu], q[iv]) for _, q, _, _, _, _ in hs]
            near = lambda h: any(math.hypot(h[0] - cu, h[1] - cv) < 0.05 for cu, cv in cs)
            assert sum(1 for h in a[5] if near(h)) == len(hs)
            ub[i] = PROFI(a[0], a[1], a[2], a[3], a[4], w[2], [(h[0], h[1], HIP_TOP_SPOT[0]) if near(h) else h for h in a[5]])
            ub.append(lo_)
            for hn, q, k_, _, _, _ in hs:
                out["screws"].append(dict(servo=f"{side}_hip_pitch", hole=hn, stack=round(abs(top - q[k_]), 2),
                                          spot=HIP_TOP_SPOT, stack_after=round(abs(floor - q[k_]), 2)))
        # ---- shank frame: ankle pitch servo back pair beside the zip-tie tunnel
        out["shank_relief"] = out.get("shank_relief", []) + _shank_screw_relief(links, frames, side)
        # ---- ankle roll servo side screws: boss / ear bump, then counterbore down to ANK_SCREW_STACK
        out["ankle_screws"] += _ankle_screw_cb(links, frames, side, i_s)
    # ---- round holes the teardrop pass left
    for ln, L in links.items():
        for pn, ss in L["parts"].items():
            key = next((k for k in LEG_PIECES if pn.endswith(k) and pn[:2] in ("R_", "L_")), None)
            if key:
                lg = _open_drops(ss, FORCE[key])
                if lg:
                    out["drops"][pn] = lg
    return out



def build_model():
    links, joints, fasteners = B19.build_model()
    LOG["v19"] = {k: B19.LOG[k] for k in ("case_holes", "wall_warnings", "pockets") if k in B19.LOG}
    LOG["hip_roll"] = [(hip_roll_A if LAYOUT == "A" else hip_roll)(links, joints, s) for s in ("R", "L")]
    LOG["renamed"] = rename_servos(links, joints)
    mp = B19._mass_parts()
    frames = X.servo_frames(links)
    LOG["seats"] = seats(links, frames, mp)
    # roll servo case holes (side plates); other seats already drilled in v19 (CASE / HORN hole sizes via env)
    LOG["case_holes"], LOG["case_holes_skipped"], LOG["wall_warnings"] = B19.case_holes(links, frames, mp)
    # the cover goes on after the screws: no holes in it
    for S in ("RL" if LAYOUT == "B" else ""):
        cv = links[f"{S}_hip_yaw_link"]["parts"][f"{S}_hip_cover"]
        for i, x in enumerate(cv):
            a = x[1]
            cv[i] = (x[0], (a[0], a[1], a[2], a[3], a[4], [h for h in a[5] if abs(h[2] - B19.CASE_HOLE_D / 2) > 1e-6]), x[2])
    LOG["case_holes"] = [h for h in LOG["case_holes"] if "cover" not in h["part"]]
    if LAYOUT == "A":
        # roll servo top-end holes (7, 10) would cut into the hub counterbores: the servo is held by its 8 side screws
        for S in "RL":
            fr = frames[f"{S}_hip_roll_servo_XM430"]
            bad = []
            for hn in (7, 10):
                p, n = X.HOLES[hn - 1]; pw, _ = X.to_world(fr, p, n); bad.append((pw[0], pw[1]))
            ss = links[f"{S}_hip_yaw_link"]["parts"][f"{S}_hip_yaw_bracket"]
            for i, x in enumerate(ss):
                a = x[1]
                if x[0] == "rprism" and a[0] == "z":
                    hs = [h for h in a[5] if not any(abs(h[0] - u) < 0.01 and abs(h[1] - v) < 0.01 for u, v in bad)]
                    ss[i] = (x[0], (a[0], a[1], a[2], a[3], a[4], hs), x[2])
        LOG["case_holes"] = [h for h in LOG["case_holes"] if not ("hip_roll_servo" in h["servo"] and h.get("hole") in (7, 10))]
        LOG["wall_warnings"] = [w for w in LOG["wall_warnings"] if not ("hip_roll_servo" in w["servo"] and w["hole"] in (7, 10))]
    entries = {f"{S}_{n}": v for S in "RL" for n, v in (("knee_servo_XM430", (2, -1)), ("ankle_pitch_servo_XC430", (2, -1)),
                                                        ("hip_pitch_servo_XM430", (2, -1)), ("hip_roll_servo_XM430", (2, -1)),
                                                        ("ankle_roll_servo_XM430", (0, +1)))}
    LOG["entry_relief"] = entry_relief(links, frames, mp, entries)
    LOG["press_fits"] = press_fits(links)
    # the leg trims below use v19 leg coordinates: in layout A the lower leg is lifted back for them
    lift = LEG_EXTRA_MM if LAYOUT == "A" else 0.0
    for S in "RL":
        for k in LOWER:
            _shift_link(links[f"{S}_{k}"], lift) if lift else None
    LOG["latch_narrow"] = narrow_latch(links)
    LOG["thin_wall_after"] = thin_wall_after(links, X.servo_frames(links))
    LOG["widen"] = widen_ranges(links)
    LOG["cable_clips"] = cable_clips(links)
    LOG["latch_gaps"] = latch_gaps(links)
    for S in "RL":
        for k in LOWER:
            _shift_link(links[f"{S}_{k}"], -lift) if lift else None
    LOG["horn_hole_sets_turned"] = horn_holes_axial(links)
    LOG["shank_plates_wider"] = shank_plates_wider(links)
    LOG["leg_lengths"] = leg_lengths(links, joints, -LEG_EXTRA_MM if LAYOUT == "A" else 0.0)
    if "theta_max_deg" not in LOG:
        LOG["theta_max_deg"] = B18.THETA_MAX
    LOG["xl_horn_fit"] = xl_horn_fit(links)
    LOG["ankle_back"] = ankle_back_reinforce(links, X.servo_frames(links))
    LOG["fdm_joints"] = fdm_joints(links, joints)
    LOG["assembly_durability"] = assembly_durability(links)
    LOG["print_robust"] = print_robust(links, joints)
    LOG["no_support"] = no_support(links)
    LOG["shank_frame_robust"] = shank_frame_robust(links)
    LOG["print_fill"] = print_fill(links, joints)
    LOG["hip_narrow"] = hip_narrow(links, joints)
    return links, joints, fasteners


TORSO_YAW = ("yaw_servo_{S}_XL430", "yaw_bearing_{S}_6805")     # torso parts on the hip yaw axis
# hip yaw inward-back limit at HIP_HALF_MM 36 (owner 2026-12-06 accepted the cut from +-20): the two ankle brackets meet
# at 16.47 deg with the other leg at 0 (sim/tests/shape_contact_hipwidth.py on this build, sim/model/shape_contact_v23.json)
# -> first contact - 1.5 = 14.97, rounded in to 14.9. Both legs inward together meet at 7.91 each (joints_v20.yaml
# hip_yaw_pair). Outward stays 20 (shape 52.4).
YAW_IN_LIMIT = {36.0: 14.9}.get(HIP_HALF_MM)    # other widths: re-run the sweep and add the value here
POCKET_WALL = 2.4           # least wall between a moved 6805 bore and a pelvis pocket (structure 2.4-3, CLAUDE.md)


def hip_narrow(links, joints):
    """legs in by HIP_IN_MM: every solid of <S>_hip_yaw_link .. <S>_foot, the link origins, the joint points, and the
    torso's yaw servo + 6805 bearing; the pelvis bores (torso_frame) and the shelf idler holes are moved below, the yaw
    servo side pad + screws follow in build21_body.yaw_side_screws (YAW_FACE). The foot sole already went out by
    FOOT_OUT_MM in widen_ranges, so the feet end up where they were; sole_rim_notch / sole_heel_trim fix the sole."""
    if not HIP_IN_MM:
        return dict(hip_half=HIP_HALF_MM, moved=0)
    rim = [sole_rim_notch(links, S) for S in "RL"] + [sole_heel_trim(links, S) for S in "RL"]
    n = 0
    for S, sg in (("R", -1), ("L", 1)):
        d = (0.0, -sg * HIP_IN_MM, 0.0)                  # toward y 0
        for k in ("hip_yaw_link", "hip_roll_link") + LOWER:
            L = links[f"{S}_{k}"]
            L["origin"] = (L["origin"][0], L["origin"][1] + d[1], L["origin"][2])
            for pn, ss in L["parts"].items():
                L["parts"][pn] = [build4.to_local(x, tuple(-c for c in d)) for x in ss]; n += len(ss)
        for t in TORSO_YAW:
            pn = t.format(S=S)
            T = links["torso"]["parts"]
            T[pn] = [build4.to_local(x, tuple(-c for c in d)) for x in T[pn]]; n += len(T[pn])
        for j in joints:
            if j["name"].startswith(S + "_") and j["child"][2:] in ("hip_yaw_link", "hip_roll_link") + LOWER:
                p = list(j["point_mm"]); p[1] = p[1] + d[1]; j["point_mm"] = tuple(p)
            if j["name"] == f"{S}_hip_yaw" and YAW_IN_LIMIT is not None:      # inward-back (R -, L +)
                if S == "R":
                    j["lower_deg"] = -YAW_IN_LIMIT
                else:
                    j["upper_deg"] = YAW_IN_LIMIT
    # pelvis 6805 bores (torso_frame) and the yaw idler clearance holes (electronics_shelf): (0, +-40) -> (0, +-HIP_HALF)
    T = links["torso"]["parts"]
    moved_holes, dropped = [], []
    for pn in ("torso_frame", "electronics_shelf"):
        for i, x in enumerate(T[pn]):
            if x[0] != "rprism" or x[1][0] != "z":
                continue
            ax, a0, a1, outer, inn, holes = x[1]
            hs = []
            for hu, hv, hr in holes:
                if abs(hu) < 1e-6 and abs(abs(hv) - 40.0) < 1e-6:
                    hv = math.copysign(HIP_HALF_MM, hv); moved_holes.append((pn, i, hr))
                hs.append((hu, hv, hr))
            if hs != list(holes):
                # pockets of the ribbed pelvis layer kept >= POCKET_WALL from the moved bores (they kept r 25 round +-40)
                keep = []
                for l in inn:
                    near = min(math.hypot(u, abs(v) - HIP_HALF_MM) for u, v, _ in l)
                    rb = max(h[2] for h in hs if abs(h[0]) < 1e-6 and abs(abs(h[1]) - HIP_HALF_MM) < 1e-6)
                    if near < rb + POCKET_WALL and len(l) <= 12 and max(abs(v) for _, v, _ in l) > 15.0:
                        dropped.append((pn, i, [round(min(u for u, _, _ in l), 1), round(max(u for u, _, _ in l), 1),
                                                round(min(v for _, v, _ in l), 1), round(max(v for _, v, _ in l), 1)]))
                        continue
                    keep.append(l)
                T[pn][i] = ("rprism", (ax, a0, a1, outer, keep, hs), x[2])
    # wall between a bore and the battery slot (build16.SLOT |y| 14.5)
    slot_wall = round(HIP_HALF_MM - 18.6 - 14.5, 2)
    return dict(hip_half=HIP_HALF_MM, hip_in=HIP_IN_MM, foot_out=FOOT_OUT_MM, moved=n, holes=moved_holes,
                pockets_filled=dropped, bore_to_slot_wall=slot_wall, rim_notch=rim)


RIM_NOTCH_X = (6.0, 34.0)   # sole rim (4 mm ring round the sole top) cut away over this x band on the inner side:
# with the sole FOOT_OUT_MM 10 + 4 out, the shank shell's inner front corner came down on the inner rim strip at ankle
# pitch -71.3 (contact x 13 .. 26 at -80, sim/tests/shape_contact_hipwidth.py); without that strip the next contact
# is at -88 (REDESIGN_TORQUE_STUDY.md 7). Plate, horn column and horn screw site untouched.


def _xcuts(loop, x, inner_side):
    """points where the vertical line x crosses the polygon loop [(u, v, r)]; returns (edge index, (x, y)) of the
    crossing nearest the leg's inner side (inner_side(y) larger = more inward)"""
    best = None
    for i in range(len(loop)):
        (u0, v0, _), (u1, v1, _) = loop[i], loop[(i + 1) % len(loop)]
        if (u0 - x) * (u1 - x) < 0:
            y = v0 + (v1 - v0) * (x - u0) / (u1 - u0)
            if best is None or inner_side(y) > inner_side(best[1][1]):
                best = (i, (x, y))
    return best


def _split_loop(loop, a, b):
    """loop with the two crossing points a, b = (edge index, (x, y)) inserted; returns the longer of the two arcs
    from a to b (vertex lists, radii kept on old corners, 0 on the new points)"""
    pts = []
    for i, q in enumerate(loop):
        pts.append(q)
        for k, (e, (x, y)) in (("a", a), ("b", b)):
            if e == i:
                pts.append((x, y, 0.0, k))
    # order within one edge (both cuts on the same edge): sort by distance from the edge start
    ia = next(i for i, q in enumerate(pts) if len(q) == 4 and q[3] == "a")
    ib = next(i for i, q in enumerate(pts) if len(q) == 4 and q[3] == "b")
    n = len(pts)
    arc1 = [pts[(ia + k) % n] for k in range((ib - ia) % n + 1)]
    arc2 = [pts[(ib + k) % n] for k in range((ia - ib) % n + 1)][::-1]
    L = lambda arc: sum(math.hypot(p[0] - q[0], p[1] - q[1]) for p, q in zip(arc, arc[1:]))
    arc = arc1 if L(arc1) >= L(arc2) else arc2
    return [(q[0], q[1], q[2] if len(q) == 3 else 0.0) for q in arc]


def sole_rim_notch(links, S):
    """the sole rim ring -> a C with the inner strip over RIM_NOTCH_X removed (build frame, before hip_narrow)"""
    s = -1 if S == "R" else 1
    ss = links[f"{S}_foot"]["parts"][f"{S}_foot_sole"]
    inner_side = lambda y: -s * y          # R legs at -y: inward = larger y; L: smaller y
    ring = lambda x: x[0] == "rprism" and x[1][0] == "z" and len(x[1][4]) == 1 and abs(x[1][2] - x[1][1] - 4.0) < 0.05
    ztop = max(x[1][2] for x in ss if ring(x))         # the rim is the topmost ring (the plate layer below has a pocket)
    out, done = [], 0
    for x in ss:
        a = x[1] if x[0] == "rprism" else None
        if not (ring(x) and abs(a[2] - ztop) < 1e-6):
            out.append(x); continue
        xa, xb = RIM_NOTCH_X
        oa, ob = _xcuts(a[3], xa, inner_side), _xcuts(a[3], xb, inner_side)
        ia, ib = _xcuts(a[4][0], xa, inner_side), _xcuts(a[4][0], xb, inner_side)
        po = _split_loop(a[3], ob, oa)                      # outer: b .. a the long way round
        pi = _split_loop(a[4][0], ia, ib)                   # inner: a .. b the long way round
        loop = po + pi
        out.append(PROFI("z", a[1], a[2], loop, [], x[2], a[5])); done += 1
        rec = dict(z=(a[1], a[2]), outer_cut=(oa[1], ob[1]), inner_cut=(ia[1], ib[1]), n=len(loop))
    assert done == 1, (S, done)
    ss[:] = out
    return dict(side=S, **{k: [tuple(round(c, 2) for c in p) for p in v] if isinstance(v, tuple) and k != "z" else v for k, v in rec.items()})


HEEL_LEDGE = 2.5    # mm the heel slab may reach past the plate's inner heel edge (printcheck.CANTILEVER 3)


def sole_heel_trim(links, S):
    """the ankle bracket's heel slab (z ring bottom .. + 6, x -58 .. -27.4) stays with the ankle when the sole goes
    HIP_IN_MM further out, so its inner corner reaches up to 6.4 mm past the plate's slanted inner heel edge: a ledge
    printcheck counts as support (36 mm2). Cut the slab along that edge + HEEL_LEDGE (at half 40 it stood 2.4 past)."""
    s = -1 if S == "R" else 1
    ss = links[f"{S}_foot"]["parts"][f"{S}_foot_sole"]
    inner_side = lambda y: -s * y
    zr = [x for x in ss if x[0] == "rprism" and x[1][0] == "z" and len(x[1][4]) == 1]
    plate = min(zr, key=lambda x: x[1][1])                 # the pocketed plate layer
    ring_bot = max(x[1][1] for x in ss if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][2] - x[1][1] - 4.0) < 0.05)
    slab = [i for i, x in enumerate(ss) if x[0] == "rprism" and x[1][0] == "z" and abs(x[1][1] - ring_bot) < 1e-6
            and abs(x[1][2] - x[1][1] - 6.0) < 0.05 and len(x[1][3]) == 4]
    assert len(slab) == 1, (S, slab)
    x = ss[slab[0]]; a = x[1]
    us = [u for u, _, _ in a[3]]
    x0, x1 = min(us), max(us)
    (_, (_, ya)), (_, (_, yb)) = _xcuts(plate[1][3], x0, inner_side), _xcuts(plate[1][3], x0 + 10.0, inner_side)
    line = lambda u: ya + (yb - ya) * (u - x0) / 10.0 - s * HEEL_LEDGE     # edge + ledge, toward the leg's inside
    f = lambda u, v: inner_side(line(u)) - inner_side(v)                    # >= 0 keeps
    loop, P = [], a[3]
    for i in range(len(P)):
        (u0, v0, r0), (u1, v1, _) = P[i], P[(i + 1) % len(P)]
        f0, f1 = f(u0, v0), f(u1, v1)
        if f0 >= 0:
            loop.append((u0, v0, r0 if f0 > 1e-9 else 0.0))
        if f0 * f1 < 0:
            t = f0 / (f0 - f1)
            loop.append((u0 + t * (u1 - u0), v0 + t * (v1 - v0), 0.0))
    if len(loop) == len(P) and all(f(u, v) >= 0 for u, v, _ in P):
        return dict(side=S, heel_trim=0)
    ss[slab[0]] = PROFI("z", a[1], a[2], loop, [], x[2], a[5])
    return dict(side=S, heel_trim=[(round(u, 2), round(v, 2)) for u, v, _ in loop], edge_at_x0=round(ya, 2))


# export_parts print directions: the defaults of export_parts.FORCE + the leg frames as in the 2026-11-26 kit (the
# horn pads touch the frames over a 0.5 mm overlap that the 1 mm voxel check of the right frames reads as a loose piece)
FORCE = {"shank_shell": "+z", "thigh_shell": "+z", "torso_cover": "+z", "antenna": "+z", "face_plate": "+x",
         "torso_side": "+z", "foot_sole": "+z", "hip_yaw_bracket": "+z", "thigh_frame": "-z", "shank_frame": "+z",
         "hip_roll_bracket": "+z", "ankle_bracket": "+x"}     # +z wins on support (280 vs 324) but stands on the two disc plate edges (33 mm2 bed)


def write(links, path):
    """build19 write with the XL430 STEP as the servo model (v19 reproduction keeps XC-430_idle.stp)"""
    return B19.write(links, path, servo_step=SERVO_STEP_XL)
servo_step_parts = B19.servo_step_parts

if __name__ == "__main__":
    links, joints, fasteners = build_model()
    os.makedirs(OUT, exist_ok=True)
    w = write(links, os.path.join(OUT, "biped_robot_v20.stp"))
    json.dump({"links": {k: {"origin": v["origin"], "parts": list(v["parts"])} for k, v in links.items()},
               "joints": joints, "fasteners": fasteners, "theta_max_deg": B18.THETA_MAX,
               "case_hole_d_mm": B19.CASE_HOLE_D, "horn_hole_d_mm": B19.HORN_HOLE_D}, open(os.path.join(OUT, "model.json"), "w"), indent=1)
    json.dump(LOG, open(os.path.join(OUT, "build20_log.json"), "w"), indent=1, default=str)
    print("entities", w.n, "roll", LOG["hip_roll"], "seats", len(LOG["seats"]), "new holes", len(LOG["case_holes"]),
          "wall warnings", len(LOG["wall_warnings"]), "entry relief", len(LOG["entry_relief"]), "press fits", len(LOG["press_fits"]))
