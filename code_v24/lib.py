"""키로 v24 공통 형상 — build123d. 단위 mm, x 앞 · y 왼쪽 · z 위.
서보 좌표계(혼 축 원점, 혼 +zs, 긴 축 ys)와 구멍 · 홈 · 포크 치수는 out24/DESIGN_v24.md 3절."""
import math
from build123d import (Align, Axis, Box, Cylinder, Face, Location, Plane, Polyline, Pos, Solid, Vector, Wire, extrude,
                       make_face, Compound, Part)

CLR = 0.4
PLATE_GAP, PLATE_FLUSH = 4.1, 4.5        # M2.5x8 판 두께: 0.4 띄운 판 / 바로 닿는 판
M25_CLR, M25_TAP = 3.2, 2.2
M2_CLR, M2_CB, M2_FLOOR = 2.4, 4.8, 2.2
FORK_IN, FORK_T = 19.0, 5.5
FORK_OUT = FORK_IN + FORK_T
GROOVE_W, GROOVE_D = 11.4, 2.4
HEAD_D, HEAD_H = 5.0, 2.0                # M2.5 냄비머리

AXV = {"x": Vector(1, 0, 0), "y": Vector(0, 1, 0), "z": Vector(0, 0, 1)}


def vec(v):
    if isinstance(v, str):
        s = -1 if v[0] == "-" else 1
        return AXV[v[-1]] * s
    return Vector(*v) if not isinstance(v, Vector) else v


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def prism(pts, axis, a0, a1):
    """다각형을 축으로 밀어냄. pts 는 축을 뺀 두 좌표: axis x -> (y,z), y -> (x,z), z -> (x,y)."""
    a0, a1 = sorted((a0, a1))
    def P(u, v):
        return {"x": (a0, u, v), "y": (u, a0, v), "z": (u, v, a0)}[axis]
    w = Wire.make_polygon([Vector(*P(u, v)) for u, v in pts], close=True)
    return Part(extrude(Face(w), amount=a1 - a0, dir=AXV[axis]).wrapped)


def cyl(p, d, r, length, r2=None):
    """p 에서 방향 d 로 길이 length 인 원기둥(r2 주면 원뿔)."""
    from build123d import Cone
    pl = Plane(origin=vec(p), z_dir=vec(d))
    al = (Align.CENTER, Align.CENTER, Align.MIN)
    s = Cylinder(r, length, align=al) if r2 is None or abs(r2 - r) < 1e-9 else Cone(r, r2, length, align=al)
    return pl * s


def tear(p, d, r, length, up=None):
    """구멍용: 원기둥 + 출력 때 위(up) 쪽 45° 꼭대기(끝은 r*1.25 에서 자름). up 이 축과 나란하거나 None 이면 원기둥."""
    c = cyl(p, d, r, length)
    if up is None:
        return c
    d, u = vec(d).normalized(), vec(up).normalized()
    if abs(d.dot(u)) > 0.5:
        return c
    s = d.cross(u)
    k = r * math.sqrt(0.5); h = r * 1.25; w = r * math.sqrt(2) - h
    o = vec(p)
    pts = [o + s * k + u * k, o + s * w + u * h, o - s * w + u * h, o - s * k + u * k, o]
    wd = Face(Wire.make_polygon(pts, close=True))
    return c + Part(extrude(wd, amount=length, dir=d).wrapped)


def fuse(*parts):
    ps = [p for p in parts if p is not None]
    out = ps[0]
    return out.fuse(*ps[1:]).clean() if len(ps) > 1 else out


def cut(a, *tools):
    ts = [t for t in tools if t is not None]
    return a.cut(*ts).clean() if ts else a


class ServoFrame:
    """서보 자세: o 혼 축 중심(몸체 두께 가운데), horn = 혼이 보는 방향, body = 몸(케이블 끝)이 뻗는 방향(−ys)."""
    def __init__(self, o, horn, body):
        self.o, self.zs, self.ys = vec(o), vec(horn).normalized(), vec(body).normalized() * -1
        self.xs = self.ys.cross(self.zs)

    def w(self, x, y, z):
        return self.o + self.xs * x + self.ys * y + self.zs * z

    def plane(self, z=0.0):
        return Plane(origin=self.w(0, 0, z), x_dir=self.xs, z_dir=self.zs)

    def lbox(self, x0, x1, y0, y1, z0, z1):
        return self.plane() * box(x0, x1, y0, y1, z0, z1)

    def lcyl(self, x, y, z0, z1, r):
        return cyl(self.w(x, y, z0), self.zs, r, z1 - z0)

    # ---- 하드웨어 겉모양(충돌 검사 · 그림)
    def body(self, grow=0.0):
        g = grow
        return self.lbox(-14.25 - g, 14.25 + g, -35.25 - g, 11.25 + g, -17 - g, 17 + g)

    def horn(self):
        return self.lcyl(0, 0, 17, 19, 10.25) + self.lcyl(0, 0, 19, 20.9, 4.0)

    def idler(self):
        return self.lcyl(0, 0, -19, -17, 10.25) + self.lcyl(0, 0, -20, -19, 4.0)

    # ---- 나사 구멍
    def side_holes(self, sx, gap=CLR, t=PLATE_GAP, up=None, rows=(-28, -4), extra=8.0):
        """옆면 xs = sx*14.25 나사 4개의 관통 구멍(바깥에서 안으로)."""
        out = []
        for y in rows:
            for z in (-6, 6):
                p = self.w(sx * 14.0, y, z)
                out.append(tear(p, self.xs * sx, M25_CLR / 2, gap + t + extra, up))
        return out

    def end_holes(self, t=PLATE_GAP, gap=CLR, up=None, extra=8.0):
        return [tear(self.w(x, -35.0, z), self.ys * -1, M25_CLR / 2, gap + t + extra, up) for x in (-8, 8) for z in (-6, 6)]

    def horn_holes(self, side=1, skip=None, t=FORK_T, up=None, extra=6.0):
        """혼(side +1)/아이들러(−1) 나사: 관통 + 머리 자리. skip = 홈이 열린 방향(세계 벡터) 쪽 나사 하나를 뺌."""
        out = []
        n = self.zs * side
        sk = vec(skip).normalized() if skip is not None else None
        for a in (0, 90, 180, 270):
            r = self.xs * math.cos(math.radians(a)) + self.ys * math.sin(math.radians(a))
            if sk is not None and r.dot(sk) > 0.9:
                continue
            p = self.o + r * 8.0 + n * (FORK_IN - 0.5)
            out.append(tear(p, n, M2_CLR / 2, t + 1.0, up))
            out.append(tear(self.o + r * 8.0 + n * (FORK_IN + M2_FLOOR), n, M2_CB / 2, t - M2_FLOOR + extra, up))
        return out

    def groove(self, side, open_dir, length):
        """포크 안쪽 면 홈: 축에서 open_dir 로 length 만큼."""
        n = self.zs * side; u = vec(open_dir).normalized(); s = n.cross(u)
        base = self.o + n * (FORK_IN - 0.5)
        hw = GROOVE_W / 2
        pts = [base + s * hw, base + s * hw + u * length, base - s * hw + u * length, base - s * hw]
        f = Face(Wire.make_polygon(pts, close=True))
        g = Part(extrude(f, amount=GROOVE_D + 0.5, dir=n).wrapped)
        return g + cyl(base, n, hw, GROOVE_D + 0.5)

    def cable_window(self, sx, up, t=PLATE_GAP, gap=CLR, w=18.0):
        """옆판의 케이블 창. up(출력 위)이 ±ys 면 그쪽 45° 지붕, 아니면 zs 쪽 지붕."""
        u = vec(up).normalized()
        n = self.xs * sx
        a = self.w(sx * 14.0, 0, 0)
        L = gap + t + 1.0
        k = u.dot(self.ys)
        if abs(k) > 0.9:
            s = 1 if k > 0 else -1
            y0, y1 = (-19.0, -10.5) if s > 0 else (-8.5, -16.0)
            top = y1 + s * (w / 2 - 1.5)
            loc = [(-w / 2, y0), (-w / 2, y1), (-1.5, top), (1.5, top), (w / 2, y1), (w / 2, y0)]
            pts = [a + self.ys * y + self.zs * z for z, y in loc]
        else:
            s = 1 if u.dot(self.zs) > 0 else -1
            loc = [(-19.0, -w / 2), (-8.5, -w / 2), (-8.5, w / 2 - 4), (-12.5, w / 2), (-15.0, w / 2), (-19.0, w / 2 - 4)]
            pts = [a + self.ys * y + self.zs * (z * s) for y, z in loc]
        f = Face(Wire.make_polygon(pts, close=True))
        return Part(extrude(f, amount=L, dir=n).wrapped)

    # ---- 나사 기록: (종류, 머리 밑면 가운데 점, 박는 방향 단위벡터, 상대) — 위 구멍 함수와 같은 자리
    def side_screws(self, sx, mate, gap=CLR, t=PLATE_GAP, rows=(-28, -4)):
        n = self.xs * sx
        return [("M2.5x8", _tup(self.w(sx * (14.25 + gap + t), y, z)), _tup(n * -1), mate) for y in rows for z in (-6, 6)]

    def end_screws(self, mate, t=PLATE_GAP, gap=CLR):
        return [("M2.5x8", _tup(self.w(x, -35.25 - gap - t, z)), _tup(self.ys), mate) for x in (-8, 8) for z in (-6, 6)]

    def horn_screws(self, side, mate, skip=None):
        """horn_holes 와 같은 고르기(skip 쪽 하나를 뺌). 머리 밑면은 혼 면에서 M2_FLOOR 바깥."""
        out = []
        n = self.zs * side
        sk = vec(skip).normalized() if skip is not None else None
        for a in (0, 90, 180, 270):
            r = self.xs * math.cos(math.radians(a)) + self.ys * math.sin(math.radians(a))
            if sk is not None and r.dot(sk) > 0.9:
                continue
            out.append(("M2x5", _tup(self.o + r * 8.0 + n * (FORK_IN + M2_FLOOR)), _tup(n * -1), mate))
        return out


def _tup(v):
    return tuple(round(c, 4) + 0.0 for c in (v.X, v.Y, v.Z))


def rrect(x0, x1, y0, y1, r):
    """둥근 네모 Face (z=0)."""
    from build123d import RectangleRounded
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, 0) * RectangleRounded(x1 - x0, y1 - y0, r)


def rprism(x0, x1, y0, y1, r, z0, z1):
    f = rrect(x0, x1, y0, y1, r)
    return Pos(0, 0, z0) * extrude(f, amount=z1 - z0)
