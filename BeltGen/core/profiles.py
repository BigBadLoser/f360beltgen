"""Timing belt profile definitions.

A profile describes one belt *type* (pitch, thicknesses, tooth shape). Tooth
shapes are built by small "tooth builder" classes that return the tooth flank
as a chain of lines/arcs in a local frame:

* ``u`` runs along the belt (direction of travel),
* ``v`` is perpendicular, ``v = 0`` is the tooth land (the belt surface
  between teeth, which sits on the pulley's outside diameter) and the tooth
  points towards negative ``v``.

The chain starts at ``(-base_width/2, 0)`` and ends at ``(+base_width/2, 0)``.

Adding a new belt type = adding a ``BeltProfile`` to ``PROFILES`` (and, if the
tooth is not GT-shaped, a new tooth builder class).
"""

import math

from .geometry import Arc, GeometryError, Line, Vec


class GTTooth:
    """Gates PowerGrip GT-style tooth: round tip, convex flanks, root fillets.

    Parameters (mm):
        height:   tooth height from land to tip
        r_tip:    tip radius
        r_flank:  flank radius
        b:        horizontal offset of the flank arc centre from the tooth axis
                  (the centre of the right flank lies on the left of the axis)
        r_root:   root fillet radius blending flank and land
    """

    def __init__(self, height, r_tip, r_flank, b, r_root):
        self.height = height
        self.r_tip = r_tip
        self.r_flank = r_flank
        self.b = b
        self.r_root = r_root
        self._segments = None
        self._base_half = None

    def _build(self):
        h, rt, rf, b, rr = self.height, self.r_tip, self.r_flank, self.b, self.r_root
        tip_c = Vec(0.0, -(h - rt))
        k = (rf - rt) ** 2 - b ** 2
        if k < 0:
            raise GeometryError("Inconsistent GT tooth parameters (flank cannot touch tip)")
        # Right flank centre (mirrored to the left of the axis), internally
        # tangent to the tip circle.
        fv = tip_c.y + math.sqrt(k)
        flank_c_r = Vec(-b, fv)
        # Root fillet centre: tangent to the land (v = 0) from below, externally
        # tangent to the flank circle.
        dv = -rr - fv
        m = (rf + rr) ** 2 - dv ** 2
        if m < 0:
            raise GeometryError("Inconsistent GT tooth parameters (fillet cannot touch flank)")
        root_c_r = Vec(-b + math.sqrt(m), -rr)

        # Tangent points (right side).
        q_tip_r = flank_c_r + (tip_c - flank_c_r).normalized() * rf
        q_root_r = flank_c_r + (root_c_r - flank_c_r).normalized() * rf
        base_r = Vec(root_c_r.x, 0.0)

        def mirror(p):
            return Vec(-p.x, p.y)

        flank_c_l = mirror(flank_c_r)
        root_c_l = mirror(root_c_r)
        q_tip_l = mirror(q_tip_r)
        q_root_l = mirror(q_root_r)
        base_l = mirror(base_r)

        segs = [
            Arc.from_center_points(root_c_l, base_l, q_root_l, ccw=False),
            Arc.from_center_points(flank_c_l, q_root_l, q_tip_l, ccw=True),
            Arc.from_center_points(tip_c, q_tip_l, q_tip_r, ccw=True),
            Arc.from_center_points(flank_c_r, q_tip_r, q_root_r, ccw=True),
            Arc.from_center_points(root_c_r, q_root_r, base_r, ccw=False),
        ]
        self._segments = segs
        self._base_half = base_r.x

    @property
    def segments(self):
        if self._segments is None:
            self._build()
        return self._segments

    @property
    def base_width(self):
        if self._base_half is None:
            self._build()
        return 2.0 * self._base_half


class TrapezoidTooth:
    """Trapezoidal tooth (MXL/XL/T-series style) with optional root/tip fillets.

    Not used by a built-in profile yet; provided as a starting point for
    adding more belt types later. Fillets are omitted when the radius is 0.
    """

    def __init__(self, height, base_width, tip_width):
        self.height = height
        self._base = base_width
        self.tip_width = tip_width

    @property
    def base_width(self):
        return self._base

    @property
    def segments(self):
        hb, ht, h = self._base / 2.0, self.tip_width / 2.0, self.height
        pts = [Vec(-hb, 0.0), Vec(-ht, -h), Vec(ht, -h), Vec(hb, 0.0)]
        return [Line(a, b) for a, b in zip(pts[:-1], pts[1:])]


class BeltProfile:
    """A belt type.

    Attributes (mm):
        pitch:          tooth pitch
        pld:            pitch line differential: distance from the tooth land
                        to the pitch line (tensile cord), measured outward
        thickness:      overall belt height (tooth tip to belt back)
        widths:         standard belt widths offered as presets
        tooth:          tooth builder (provides ``segments``, ``base_width``,
                        ``height``)
    """

    def __init__(self, pid, name, pitch, pld, thickness, widths, tooth, notes=""):
        self.id = pid
        self.name = name
        self.pitch = float(pitch)
        self.pld = float(pld)
        self.thickness = float(thickness)
        self.widths = tuple(float(w) for w in widths)
        self.tooth = tooth
        self.notes = notes

    @property
    def tooth_height(self):
        return self.tooth.height

    def back_offset(self, thickness=None):
        """Distance from the pitch line to the belt back."""
        t = self.thickness if thickness is None else thickness
        return t - self.tooth_height - self.pld

    def pitch_diameter(self, teeth):
        """Pitch diameter of a pulley with ``teeth`` teeth."""
        return teeth * self.pitch / math.pi

    def outside_diameter(self, teeth):
        """Outside diameter of a toothed pulley (where the belt land sits)."""
        return self.pitch_diameter(teeth) - 2.0 * self.pld


GT2_2MM = BeltProfile(
    pid="GT2-2mm",
    name="GT2 2 mm pitch",
    pitch=2.0,
    pld=0.254,
    thickness=1.38,
    widths=(6.0, 9.0),
    tooth=GTTooth(height=0.75, r_tip=0.555, r_flank=1.0, b=0.40, r_root=0.15),
    notes="Common 3D-printer GT2 belt (1.38 mm thick). Genuine Gates 2MGT is 1.52 mm; "
          "override the thickness if needed.",
)

PROFILES = [GT2_2MM]


def get_profile(pid):
    for p in PROFILES:
        if p.id == pid:
            return p
    raise KeyError(pid)
