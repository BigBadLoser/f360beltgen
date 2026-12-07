import math

from BeltGen.core.geometry import Vec
from BeltGen.core.path import CirclePrim, LinePrim


def tangent_line(c1, r1, ccw1, c2, r2, ccw2):
    """Belt tangent from circle 1 to circle 2 for the given wrap directions.

    ``ccw`` True means the belt wraps that circle turning left (circle centre on
    the left of travel). Returns (p1, p2).
    """
    rho1 = r1 if ccw1 else -r1
    rho2 = r2 if ccw2 else -r2
    D = c2 - c1
    dist = D.length()
    phi = D.angle()
    k = (rho1 - rho2) / dist
    base = math.acos(max(-1.0, min(1.0, k)))
    for th in (phi + base, phi - base):
        n = Vec(math.cos(th), math.sin(th))  # right-hand normal of travel
        d = Vec(-n.y, n.x)
        p1 = c1 + n * rho1
        p2 = c2 + n * rho2
        if (p2 - p1).dot(d) > 0 and abs((p2 - p1).normalized().dot(d) - 1) < 1e-9:
            return p1, p2
    raise AssertionError("no tangent found")


def pulley_loop(pulleys):
    """Closed belt path through ``pulleys`` = [(center, radius, ccw), ...].

    Returns primitives: full circles plus tangent lines.
    """
    prims = []
    n = len(pulleys)
    for i in range(n):
        c1, r1, w1 = pulleys[i]
        c2, r2, w2 = pulleys[(i + 1) % n]
        p1, p2 = tangent_line(c1, r1, w1, c2, r2, w2)
        prims.append(LinePrim(p1, p2))
    for c, r, _ in pulleys:
        prims.append(CirclePrim(c, r))
    return prims


def polyline_self_intersects(pts, closed=True, skip=2):
    """True if the polyline has non-adjacent segment intersections."""
    segs = list(zip(pts[:-1], pts[1:]))
    if closed and pts[0].dist(pts[-1]) > 1e-9:
        segs.append((pts[-1], pts[0]))
    cell = 0.25
    grid = {}
    for i, (a, b) in enumerate(segs):
        x0, x1 = sorted((a.x, b.x))
        y0, y1 = sorted((a.y, b.y))
        for gx in range(int(math.floor(x0 / cell)), int(math.floor(x1 / cell)) + 1):
            for gy in range(int(math.floor(y0 / cell)), int(math.floor(y1 / cell)) + 1):
                grid.setdefault((gx, gy), []).append(i)

    def cross(o, a, b):
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)

    def inter(p1, p2, p3, p4):
        d1 = cross(p3, p4, p1)
        d2 = cross(p3, p4, p2)
        d3 = cross(p1, p2, p3)
        d4 = cross(p1, p2, p4)
        return (d1 * d2 < -1e-14) and (d3 * d4 < -1e-14)

    n = len(segs)
    checked = set()
    for ids in grid.values():
        for ii in range(len(ids)):
            for jj in range(ii + 1, len(ids)):
                i, j = ids[ii], ids[jj]
                if (i, j) in checked:
                    continue
                checked.add((i, j))
                if abs(i - j) <= skip or (closed and n - abs(i - j) <= skip):
                    continue
                if inter(*segs[i], *segs[j]):
                    return True
    return False


def assert_chain_closed(loop, tol=1e-6):
    for a, b in zip(loop, loop[1:] + loop[:1]):
        assert a.end.dist(b.start) < tol, (a, b, a.end.dist(b.start))
