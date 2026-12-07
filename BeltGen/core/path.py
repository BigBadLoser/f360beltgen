"""Belt paths: ordered, tangent-continuous chains of lines and arcs.

``build_path`` turns an unordered bag of sketch primitives (lines, arcs and
full circles) into a directed :class:`Path`. Full circles are allowed so that
a typical belt sketch -- pulley circles joined by tangent lines -- works
without trimming: each circle is replaced by the arc the belt wraps, chosen so
the path stays tangent-continuous.
"""

import bisect
import math

from .geometry import EPS, TAU, Arc, GeometryError, Line, angle_between, loop_signed_area


class PathError(ValueError):
    """User-facing problem with the selected path."""


# --------------------------------------------------------------------------
# Input primitives
# --------------------------------------------------------------------------

class LinePrim:
    def __init__(self, p0, p1):
        self.p0, self.p1 = p0, p1


class ArcPrim:
    """Arc given by start, a point on the arc, and end."""

    def __init__(self, p0, pm, p1):
        self.p0, self.pm, self.p1 = p0, pm, p1


class CirclePrim:
    def __init__(self, center, radius):
        self.center, self.radius = center, float(radius)


# --------------------------------------------------------------------------
# Path
# --------------------------------------------------------------------------

class Path:
    """Directed chain of segments parametrised by arc length ``s``."""

    def __init__(self, segments, closed):
        if not segments:
            raise PathError("Path is empty")
        self.segments = list(segments)
        self.closed = bool(closed)
        self._cum = [0.0]
        for seg in self.segments:
            self._cum.append(self._cum[-1] + seg.length)

    @property
    def length(self):
        return self._cum[-1]

    def seg_start(self, i):
        return self._cum[i]

    def _wrap(self, s):
        if self.closed:
            L = self.length
            s = s % L
            if s < 0:
                s += L
        return s

    def locate(self, s):
        """Return (segment index, local arc length) for path position ``s``."""
        s = self._wrap(s)
        L = self.length
        if s <= 0:
            return 0, 0.0
        if s >= L:
            i = len(self.segments) - 1
            return i, self.segments[i].length
        i = bisect.bisect_right(self._cum, s) - 1
        i = max(0, min(i, len(self.segments) - 1))
        return i, s - self._cum[i]

    def point_at(self, s):
        i, t = self.locate(s)
        return self.segments[i].point_at(t)

    def tangent_at(self, s):
        i, t = self.locate(s)
        return self.segments[i].tangent_at(t)

    def normal_at(self, s):
        """Unit normal pointing to the left of the travel direction."""
        return self.tangent_at(s).perp()

    def offset_point(self, s, d):
        """Point at ``s`` offset by ``d`` to the left."""
        i, t = self.locate(s)
        seg = self.segments[i]
        return seg.point_at(t) + seg.tangent_at(t).perp() * d

    def offset(self, d):
        """Whole path offset by ``d`` to the left (negative = right)."""
        if abs(d) < EPS:
            return self
        try:
            segs = [seg.offset(d) for seg in self.segments]
        except GeometryError as e:
            raise PathError(str(e))
        return Path(segs, self.closed)

    def reversed(self):
        return Path([s.reversed() for s in reversed(self.segments)], self.closed)

    def signed_area(self):
        if not self.closed:
            raise ValueError("Signed area is only defined for closed paths")
        return loop_signed_area(self.segments)

    def total_turning(self):
        """Sum of signed turning (radians), positive = turning left overall."""
        return sum(s.sweep for s in self.segments if s.kind == "arc")

    def min_radius(self):
        radii = [s.radius for s in self.segments if s.kind == "arc"]
        return min(radii) if radii else math.inf

    def sub_segments(self, s0, s1, offset=0.0):
        """Segments covering [s0, s1], optionally offset to the left by ``offset``.

        For closed paths ``s1`` may exceed ``s0`` by up to one path length and
        the range may wrap around the start point. Zero-length pieces are dropped.
        """
        out = []
        if s1 - s0 <= 1e-9:
            return out
        L = self.length
        if self.closed:
            base = math.floor(s0 / L) * L
            s0 -= base
            s1 -= base
        else:
            s0 = max(0.0, s0)
            s1 = min(L, s1)
        n = len(self.segments)
        # Iterate over (possibly repeated) segment indices covering the range.
        k = 0
        lap = 0.0
        i = 0
        while True:
            seg = self.segments[i]
            a = lap + self._cum[i]
            b = a + seg.length
            lo, hi = max(a, s0), min(b, s1)
            if hi - lo > 1e-9:
                piece = seg.sub(lo - a, hi - a)
                if offset:
                    piece = piece.offset(offset)
                out.append(piece)
            if b >= s1 - 1e-12:
                break
            i += 1
            if i == n:
                if not self.closed:
                    break
                i = 0
                lap += L
            k += 1
            if k > 4 * n + 4:
                break
        return out


# --------------------------------------------------------------------------
# Path construction from primitives
# --------------------------------------------------------------------------

def _fmt(p):
    return "(%.2f, %.2f)" % (p.x, p.y)


class _Element:
    """A path element before orientation. ``kind``: line, arc or link."""

    def __init__(self, kind, p0, p1, seg=None, center=None, radius=None):
        self.kind = kind
        self.p0 = p0
        self.p1 = p1
        self.seg = seg          # oriented p0 -> p1 for line/arc
        self.center = center    # for circle links
        self.radius = radius
        self.n0 = None
        self.n1 = None


def build_path(prims, tol=0.005, angle_tol_deg=0.5):
    """Order and orient primitives into a tangent-continuous :class:`Path`.

    ``tol`` is the distance (mm) under which end points are considered
    coincident; ``angle_tol_deg`` the largest allowed kink between segments.
    """
    prims = list(prims)
    if not prims:
        raise PathError("Select at least one sketch curve for the belt path.")

    circles = [p for p in prims if isinstance(p, CirclePrim)]
    others = [p for p in prims if not isinstance(p, CirclePrim)]

    if not others:
        if len(circles) == 1:
            c = circles[0]
            arc = Arc(c.center, c.radius, -math.pi / 2.0, TAU)
            return Path([arc], closed=True)
        raise PathError(
            "Only circles were selected. Connect the pulley circles with tangent "
            "lines (or trim them to arcs) so the belt path is a single chain.")

    elements = []
    for p in others:
        if isinstance(p, LinePrim):
            if p.p0.dist(p.p1) < tol:
                continue
            elements.append(_Element("line", p.p0, p.p1, seg=Line(p.p0, p.p1)))
        elif isinstance(p, ArcPrim):
            try:
                arc = Arc.from_three_points(p.p0, p.pm, p.p1)
            except GeometryError:
                elements.append(_Element("line", p.p0, p.p1, seg=Line(p.p0, p.p1)))
                continue
            elements.append(_Element("arc", arc.start, arc.end, seg=arc))
        else:
            raise PathError("Unsupported path primitive: %r" % (p,))

    if not elements:
        raise PathError("The selected curves have no length.")

    # Replace every full circle with a "link" between the two end points that
    # touch it.
    for c in circles:
        touching = []
        for e in elements:
            for p in (e.p0, e.p1):
                if abs(p.dist(c.center) - c.radius) <= tol:
                    if not any(p.dist(q) <= tol for q in touching):
                        touching.append(p)
        if len(touching) != 2:
            raise PathError(
                "The circle at %s (r=%.2f mm) touches %d path end point(s); it must "
                "touch exactly 2 (one where the belt arrives, one where it leaves). "
                "Draw tangent lines that end on the circle, or trim the circle to an arc."
                % (_fmt(c.center), c.radius, len(touching)))
        elements.append(_Element("link", touching[0], touching[1],
                                  center=c.center, radius=c.radius))

    # Cluster end points into nodes.
    nodes = []

    def node_of(p):
        for i, q in enumerate(nodes):
            if p.dist(q) <= tol:
                return i
        nodes.append(p)
        return len(nodes) - 1

    adj = {}
    for idx, e in enumerate(elements):
        e.n0 = node_of(e.p0)
        e.n1 = node_of(e.p1)
        if e.n0 == e.n1:
            raise PathError("A path segment starts and ends at the same point %s." % _fmt(e.p0))
        adj.setdefault(e.n0, []).append(idx)
        adj.setdefault(e.n1, []).append(idx)

    for n, els in adj.items():
        if len(els) > 2:
            raise PathError(
                "The path branches at %s (%d curves meet there). A belt path must be a "
                "single chain without branches." % (_fmt(nodes[n]), len(els)))

    ends = [n for n, els in adj.items() if len(els) == 1]
    if len(ends) not in (0, 2):
        raise PathError("The selected curves do not form one continuous chain "
                        "(found %d loose ends)." % len(ends))
    closed = not ends

    # Choose a starting element/direction.
    if closed:
        start_idx = next(i for i, e in enumerate(elements) if e.kind != "link")
        start_node = elements[start_idx].n0
    else:
        start_node = ends[0]
        start_idx = adj[start_node][0]

    ordered = []  # (element, forward: bool)
    visited = set()
    node = start_node
    idx = start_idx
    while idx is not None and idx not in visited:
        e = elements[idx]
        visited.add(idx)
        forward = e.n0 == node
        ordered.append((e, forward))
        node = e.n1 if forward else e.n0
        nxt = [j for j in adj[node] if j != idx]
        idx = nxt[0] if nxt else None

    if len(visited) != len(elements):
        raise PathError("The selected curves form %s separate chains; select a single "
                        "connected belt path." % ("several" if len(visited) else "no"))

    # Orient elements into segments.
    segments = []
    for k, (e, forward) in enumerate(ordered):
        if e.kind in ("line", "arc"):
            seg = e.seg if forward else e.seg.reversed()
        else:
            a = e.p0 if forward else e.p1
            b = e.p1 if forward else e.p0
            if segments:
                t_in = segments[-1].end_tangent()
            else:  # cannot happen for valid input, but stay safe
                t_in = None
            # Prefer matching the outgoing tangent of the previous segment; fall
            # back to the next segment's incoming tangent.
            radial = (a - e.center).normalized()
            t_ccw = radial.perp()
            if t_in is not None and abs(t_in.dot(t_ccw)) > 1e-6:
                ccw = t_in.dot(t_ccw) > 0
            else:
                ne, nf = ordered[(k + 1) % len(ordered)]
                nseg = ne.seg if nf else ne.seg.reversed()
                t_out = nseg.start_tangent()
                radial_b = (b - e.center).normalized()
                ccw = t_out.dot(radial_b.perp()) > 0
            seg = Arc.from_center_points(e.center, a, b, ccw)
            # Keep the exact radius of the selected circle.
            seg = Arc(e.center, e.radius, seg.a0, seg.sweep)
        segments.append(seg)

    # Tangency check.
    max_kink = math.radians(angle_tol_deg)
    pairs = list(zip(segments[:-1], segments[1:]))
    if closed:
        pairs.append((segments[-1], segments[0]))
    for a, b in pairs:
        ang = angle_between(a.end_tangent(), b.start_tangent())
        if ang > max_kink:
            raise PathError(
                "The path has a sharp corner of %.1f deg at %s. Belt paths must be "
                "tangent-continuous: join straight runs with arcs or pulley circles "
                "and add tangent constraints." % (math.degrees(ang), _fmt(a.end)))

    return Path(segments, closed)
