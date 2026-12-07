"""2D geometry primitives used by the belt generator.

Everything in this module is plain Python (no Fusion 360 dependency) so it can
be unit tested outside of Fusion. All lengths are in millimetres, all angles in
radians. Curves are directed: they have a start and an end, and "left" means
the left-hand side when travelling from start to end.
"""

import math

TAU = 2.0 * math.pi
EPS = 1e-9


class GeometryError(ValueError):
    """Raised when geometry cannot be constructed (e.g. an offset collapses)."""


class Vec:
    __slots__ = ("x", "y")

    def __init__(self, x, y):
        self.x = float(x)
        self.y = float(y)

    def __add__(self, o):
        return Vec(self.x + o.x, self.y + o.y)

    def __sub__(self, o):
        return Vec(self.x - o.x, self.y - o.y)

    def __mul__(self, k):
        return Vec(self.x * k, self.y * k)

    __rmul__ = __mul__

    def __truediv__(self, k):
        return Vec(self.x / k, self.y / k)

    def __neg__(self):
        return Vec(-self.x, -self.y)

    def __iter__(self):
        yield self.x
        yield self.y

    def __repr__(self):
        return "Vec(%.6f, %.6f)" % (self.x, self.y)

    def dot(self, o):
        return self.x * o.x + self.y * o.y

    def cross(self, o):
        return self.x * o.y - self.y * o.x

    def length(self):
        return math.hypot(self.x, self.y)

    def dist(self, o):
        return math.hypot(self.x - o.x, self.y - o.y)

    def normalized(self):
        n = self.length()
        if n < EPS:
            raise GeometryError("Cannot normalise a zero-length vector")
        return Vec(self.x / n, self.y / n)

    def perp(self):
        """Vector rotated +90 degrees (points to the left of this direction)."""
        return Vec(-self.y, self.x)

    def angle(self):
        return math.atan2(self.y, self.x)

    @staticmethod
    def polar(r, a):
        return Vec(r * math.cos(a), r * math.sin(a))


def angle_between(a, b):
    """Unsigned angle between two vectors, radians in [0, pi]."""
    na, nb = a.length(), b.length()
    if na < EPS or nb < EPS:
        return 0.0
    c = max(-1.0, min(1.0, a.dot(b) / (na * nb)))
    return math.acos(c)


def ccw_delta(a0, a1):
    """Counter-clockwise angular distance from a0 to a1, in [0, 2pi)."""
    d = (a1 - a0) % TAU
    return d


class Frame:
    """Orthonormal 2D frame: maps local (u, v) to origin + u*ex + v*ey.

    ``ey`` need not be ``ex.perp()``; when it is ``-ex.perp()`` the frame is a
    reflection (det == -1) and arc directions flip accordingly.
    """

    __slots__ = ("origin", "ex", "ey", "det")

    def __init__(self, origin, ex, ey):
        self.origin = origin
        self.ex = ex
        self.ey = ey
        self.det = 1.0 if ex.cross(ey) > 0 else -1.0

    def apply(self, p):
        return self.origin + self.ex * p.x + self.ey * p.y


class Line:
    kind = "line"
    __slots__ = ("p0", "p1")

    def __init__(self, p0, p1):
        self.p0 = p0
        self.p1 = p1

    def __repr__(self):
        return "Line(%r -> %r)" % (self.p0, self.p1)

    @property
    def start(self):
        return self.p0

    @property
    def end(self):
        return self.p1

    @property
    def length(self):
        return self.p0.dist(self.p1)

    def direction(self):
        return (self.p1 - self.p0).normalized()

    def point_at(self, t):
        """Point at arc-length ``t`` from the start."""
        L = self.length
        if L < EPS:
            return self.p0
        return self.p0 + (self.p1 - self.p0) * (t / L)

    def tangent_at(self, t=0.0):
        return self.direction()

    def start_tangent(self):
        return self.direction()

    def end_tangent(self):
        return self.direction()

    def curvature(self):
        return 0.0

    def mid(self):
        return (self.p0 + self.p1) * 0.5

    def reversed(self):
        return Line(self.p1, self.p0)

    def offset(self, d):
        """Offset by ``d`` to the left (negative = right)."""
        n = self.direction().perp() * d
        return Line(self.p0 + n, self.p1 + n)

    def sub(self, t0, t1):
        return Line(self.point_at(t0), self.point_at(t1))

    def transformed(self, frame):
        return Line(frame.apply(self.p0), frame.apply(self.p1))

    def signed_area_term(self):
        return 0.5 * (self.p0.x * self.p1.y - self.p1.x * self.p0.y)

    def sample(self, n=1):
        return [self.point_at(self.length * i / n) for i in range(n + 1)]


class Arc:
    """Circular arc. ``sweep`` > 0 is counter-clockwise, < 0 clockwise."""

    kind = "arc"
    __slots__ = ("center", "radius", "a0", "sweep")

    def __init__(self, center, radius, a0, sweep):
        if radius <= EPS:
            raise GeometryError("Arc radius must be positive (got %g)" % radius)
        self.center = center
        self.radius = float(radius)
        self.a0 = float(a0)
        self.sweep = float(sweep)

    def __repr__(self):
        return "Arc(c=%r, r=%.6f, a0=%.4f, sweep=%.4f)" % (
            self.center, self.radius, self.a0, self.sweep)

    @staticmethod
    def from_center_points(center, p_start, p_end, ccw):
        """Arc around ``center`` from ``p_start`` to ``p_end`` in the given direction.

        If start and end coincide the arc is a full circle.
        """
        r = center.dist(p_start)
        a0 = (p_start - center).angle()
        a1 = (p_end - center).angle()
        d = ccw_delta(a0, a1)
        if d < 1e-12:
            d = TAU
        sweep = d if ccw else d - TAU
        if not ccw and abs(sweep) < 1e-12:
            sweep = -TAU
        return Arc(center, r, a0, sweep)

    @staticmethod
    def from_three_points(p0, pm, p1):
        """Arc from ``p0`` through ``pm`` to ``p1``."""
        ax, ay = p0.x, p0.y
        bx, by = pm.x, pm.y
        cx, cy = p1.x, p1.y
        d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
        if abs(d) < 1e-12:
            raise GeometryError("Arc points are collinear")
        a2 = ax * ax + ay * ay
        b2 = bx * bx + by * by
        c2 = cx * cx + cy * cy
        ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d
        uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d
        center = Vec(ux, uy)
        # Walking p0 -> pm -> p1 along a CCW arc turns left.
        ccw = (pm - p0).cross(p1 - pm) > 0
        return Arc.from_center_points(center, p0, p1, ccw)

    @property
    def ccw(self):
        return self.sweep > 0

    @property
    def sign(self):
        return 1.0 if self.sweep > 0 else -1.0

    @property
    def length(self):
        return self.radius * abs(self.sweep)

    def angle_at(self, t):
        return self.a0 + self.sign * t / self.radius

    def point_at(self, t):
        return self.center + Vec.polar(self.radius, self.angle_at(t))

    def tangent_at(self, t):
        a = self.angle_at(t)
        return Vec(-math.sin(a), math.cos(a)) * self.sign

    @property
    def start(self):
        return self.center + Vec.polar(self.radius, self.a0)

    @property
    def end(self):
        return self.center + Vec.polar(self.radius, self.a0 + self.sweep)

    def start_tangent(self):
        return self.tangent_at(0.0)

    def end_tangent(self):
        return self.tangent_at(self.length)

    def curvature(self):
        """Signed curvature: positive when turning left (CCW)."""
        return self.sign / self.radius

    def mid(self):
        return self.center + Vec.polar(self.radius, self.a0 + 0.5 * self.sweep)

    def reversed(self):
        return Arc(self.center, self.radius, self.a0 + self.sweep, -self.sweep)

    def offset(self, d):
        """Offset by ``d`` to the left. For a CCW arc left is towards the centre."""
        r = self.radius - d * self.sign
        if r <= 1e-6:
            raise GeometryError(
                "Offset of %.3f mm collapses an arc of radius %.3f mm at (%.2f, %.2f)"
                % (abs(d), self.radius, self.center.x, self.center.y))
        return Arc(self.center, r, self.a0, self.sweep)

    def sub(self, t0, t1):
        return Arc(self.center, self.radius, self.angle_at(t0),
                   self.sign * (t1 - t0) / self.radius)

    def transformed(self, frame):
        c = frame.apply(self.center)
        s = frame.apply(self.start)
        return Arc(c, self.radius, (s - c).angle(), self.sweep * frame.det)

    def signed_area_term(self):
        r = self.radius
        cx, cy = self.center.x, self.center.y
        a0 = self.a0
        a1 = self.a0 + self.sweep
        return 0.5 * (r * (cx * (math.sin(a1) - math.sin(a0))
                           - cy * (math.cos(a1) - math.cos(a0)))
                      + r * r * self.sweep)

    def sample(self, n=None):
        if n is None:
            n = max(2, int(math.ceil(abs(self.sweep) / (math.pi / 36))))
        return [self.point_at(self.length * i / n) for i in range(n + 1)]


def loop_signed_area(segments):
    """Signed area enclosed by a closed chain of segments (CCW positive)."""
    return sum(s.signed_area_term() for s in segments)


def sample_chain(segments):
    """Polyline approximation of a chain of segments (for tests/previews)."""
    pts = []
    for s in segments:
        sp = s.sample()
        if pts:
            sp = sp[1:]
        pts.extend(sp)
    return pts
