"""Belt outline generation.

Given a :class:`~.path.Path` and a :class:`~.profiles.BeltProfile`, produce
the 2D cross-section outline of the belt in the path's plane as one or two
closed loops of lines/arcs:

* closed belt path -> two loops (belt back, toothed side), the belt is the
  region between them;
* open belt path   -> one loop (toothed side, end cap, back, end cap).

Teeth are placed rigidly (they are not bent around pulleys): each tooth's base
chord sits on the tooth land, centred on its pitch position. Between teeth the
land follows the exact offset of the pitch line.
"""

import math

from .geometry import EPS, Frame, Line, loop_signed_area
from .path import PathError

# Which curve the user's sketch path represents.
REF_PITCH = "pitch"      # belt pitch line (pulley pitch diameter)
REF_LAND = "land"        # tooth land (toothed pulley outside diameter)
REF_TIPS = "tips"        # tooth tips (smooth idler running on the tooth side)
REF_BACK = "back"        # belt back (smooth idler running on the back side)
REFERENCES = (REF_PITCH, REF_LAND, REF_TIPS, REF_BACK)

DETAIL_FULL = "full"
DETAIL_SIMPLE = "simple"


class BeltError(ValueError):
    """User-facing problem while generating a belt."""


class BeltOptions:
    def __init__(self, profile, width, thickness=None, reference=REF_PITCH,
                 flip=False, phase=0.0, detail=DETAIL_FULL):
        self.profile = profile
        self.width = float(width)
        self.thickness = profile.thickness if thickness is None else float(thickness)
        if reference not in REFERENCES:
            raise ValueError("Unknown reference %r" % reference)
        self.reference = reference
        self.flip = bool(flip)
        self.phase = float(phase)
        self.detail = detail


class BeltResult:
    def __init__(self, loops, pitch_path, side, teeth, closed, info):
        self.loops = loops            # list of closed segment chains
        self.pitch_path = pitch_path  # Path of the belt pitch line
        self.side = side              # +1: teeth on the left of the path, -1: right
        self.teeth = teeth            # number of teeth generated
        self.closed = closed
        self.info = info              # dict of report values

    def area(self):
        """Cross-section area (mm^2) of the outline."""
        if self.closed:
            return abs(abs(loop_signed_area(self.loops[0])) - abs(loop_signed_area(self.loops[1])))
        return abs(loop_signed_area(self.loops[0]))


def _solve_half_span(land_pt, s, width, closed_len):
    """Find h so that |land(s+h) - land(s-h)| == width (bisection)."""
    target = width
    lo, hi = 0.0, width
    if closed_len is not None:
        hi = min(hi, 0.49 * closed_len)
    # Expand if the land is strongly compressed (very tight bend).
    for _ in range(8):
        if land_pt(s + hi).dist(land_pt(s - hi)) >= target:
            break
        hi *= 1.5
        if closed_len is not None and hi > 0.49 * closed_len:
            raise BeltError("The belt loop is too small for its teeth.")
    else:
        raise BeltError("Could not place a tooth at s=%.2f mm (bend too tight?)" % s)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if land_pt(s + mid).dist(land_pt(s - mid)) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def resolve_side(path, flip):
    """Which side of the path the teeth go on: +1 = left, -1 = right.

    Closed paths are normalised to CCW, so "left" is the inside of the loop and
    teeth go inside by default. For open paths the default is the side the path
    turns towards overall (where the pulleys are).
    """
    if path.closed:
        side = 1
    else:
        side = 1 if path.total_turning() >= 0 else -1
    return -side if flip else side


def to_pitch_path(path, profile, reference, side, thickness):
    """Convert the user's path to the belt pitch line."""
    pld = profile.pld
    h = profile.tooth_height
    back = thickness - h - pld
    if reference == REF_PITCH:
        d = 0.0
    elif reference == REF_LAND:
        d = -side * pld
    elif reference == REF_TIPS:
        d = -side * (pld + h)
    elif reference == REF_BACK:
        d = side * back
    else:
        raise ValueError(reference)
    try:
        return path.offset(d)
    except PathError as e:
        raise BeltError(str(e))


def plan_teeth(pitch_len, closed, pitch, phase, nominal_count=None):
    """Tooth centre positions (pitch-line arc length) and effective pitch."""
    if closed:
        n = nominal_count or max(1, int(round(pitch_len / pitch)))
        eff = pitch_len / n
        start = phase % eff
        return [start + k * eff for k in range(n)], eff
    start = (pitch / 2.0 + phase) % pitch
    centres = []
    s = start
    while s <= pitch_len + EPS:
        centres.append(s)
        s += pitch
    return centres, pitch


def generate_belt(path, opts):
    """Generate the belt outline. Returns a :class:`BeltResult`."""
    prof = opts.profile
    if opts.width <= 0:
        raise BeltError("Belt width must be positive.")
    back_off = opts.thickness - prof.tooth_height - prof.pld
    if back_off <= 0.01:
        raise BeltError("Belt thickness %.2f mm is too small for a %.2f mm tooth."
                        % (opts.thickness, prof.tooth_height))

    if path.closed and path.signed_area() < 0:
        path = path.reversed()
    side = resolve_side(path, opts.flip)
    pitch_path = to_pitch_path(path, prof, opts.reference, side, opts.thickness)
    L = pitch_path.length
    if L < prof.pitch:
        raise BeltError("The belt path is shorter than one tooth pitch.")

    pld = prof.pld
    h = prof.tooth_height

    try:
        back_path = pitch_path.offset(-side * back_off)
    except PathError as e:
        raise BeltError("Belt back: " + str(e))

    info = {
        "closed": pitch_path.closed,
        "path_length": path.length,
        "pitch_length": L,
        "pitch": prof.pitch,
        "min_radius": pitch_path.min_radius(),
    }

    if opts.detail == DETAIL_SIMPLE:
        try:
            tooth_side = pitch_path.offset(side * (pld + h))
        except PathError as e:
            raise BeltError("Tooth envelope: " + str(e))
        centres, eff = plan_teeth(L, pitch_path.closed, prof.pitch, opts.phase)
        info["teeth"] = len(centres) if pitch_path.closed else int(math.floor(L / prof.pitch))
        info["effective_pitch"] = eff
        if pitch_path.closed:
            loops = [back_path.segments, tooth_side.segments]
        else:
            loops = [_open_loop(tooth_side.segments, back_path, pitch_path, side, pld + h)]
        return BeltResult(loops, pitch_path, side, 0, pitch_path.closed, info)

    # Full detail.
    try:
        pitch_path.offset(side * pld)  # validates land radii
    except PathError as e:
        raise BeltError("Tooth land: " + str(e))

    tooth = prof.tooth
    base_w = tooth.base_width
    tooth_segs = tooth.segments
    closed = pitch_path.closed

    def land_pt(s):
        if not closed:
            s = min(max(s, 0.0), L)
        return pitch_path.offset_point(s, side * pld)

    centres, eff = plan_teeth(L, closed, prof.pitch, opts.phase)

    teeth = []  # (s_start, s_end, segments)
    for sc in centres:
        hs = _solve_half_span(land_pt, sc, base_w, L if closed else None)
        s0, s1 = sc - hs, sc + hs
        if not closed and (s0 < 0.02 or s1 > L - 0.02):
            continue
        a, b = land_pt(s0), land_pt(s1)
        ex = (b - a).normalized()
        ey_back = ex.perp() * (-side)
        frame = Frame((a + b) * 0.5, ex, ey_back)
        teeth.append((s0, s1, [seg.transformed(frame) for seg in tooth_segs]))

    if not teeth and closed:
        raise BeltError("No teeth could be placed on the belt.")

    # Check spacing.
    for i in range(1, len(teeth)):
        if teeth[i][0] < teeth[i - 1][1] - 1e-6:
            raise BeltError(
                "Neighbouring teeth overlap near s=%.1f mm: the path bends too tightly "
                "(minimum pitch-line radius here is %.2f mm)." % (teeth[i][0], pitch_path.min_radius()))
    if closed and len(teeth) > 1 and teeth[0][0] + L < teeth[-1][1] - 1e-6:
        raise BeltError("Neighbouring teeth overlap at the belt seam (bend too tight).")

    land_off = side * pld
    tooth_chain = []
    if closed:
        for i, (s0, s1, segs) in enumerate(teeth):
            ps1 = teeth[i - 1][1]
            if i == 0:
                ps1 -= L
            tooth_chain.extend(pitch_path.sub_segments(ps1, s0, land_off))
            tooth_chain.extend(segs)
        loops = [back_path.segments, tooth_chain]
    else:
        cursor = 0.0
        for s0, s1, segs in teeth:
            tooth_chain.extend(pitch_path.sub_segments(cursor, s0, land_off))
            tooth_chain.extend(segs)
            cursor = s1
        tooth_chain.extend(pitch_path.sub_segments(cursor, L, land_off))
        loops = [_open_loop(tooth_chain, back_path, pitch_path, side, pld)]

    info["teeth"] = len(teeth)
    info["effective_pitch"] = eff
    return BeltResult(loops, pitch_path, side, len(teeth), closed, info)


def _open_loop(tooth_chain, back_path, pitch_path, side, tooth_off):
    """Close an open belt: tooth side forward, end cap, back reversed, end cap."""
    L = pitch_path.length
    land_end = pitch_path.offset_point(L, side * tooth_off)
    back_end = back_path.segments[-1].end
    back_start = back_path.segments[0].start
    land_start = pitch_path.offset_point(0.0, side * tooth_off)
    loop = list(tooth_chain)
    loop.append(Line(land_end, back_end))
    loop.extend(s.reversed() for s in reversed(back_path.segments))
    loop.append(Line(back_start, land_start))
    return loop


def describe(result, opts):
    """Human-readable summary lines for the command dialog."""
    i = result.info
    prof = opts.profile
    lines = []
    kind = "Closed loop" if i["closed"] else "Open belt"
    lines.append("%s, pitch length %.2f mm" % (kind, i["pitch_length"]))
    if i["closed"]:
        n = i["teeth"]
        nominal = n * prof.pitch
        diff = i["pitch_length"] - nominal
        lines.append("%d teeth -> %g mm closed belt (%s-%g-%g)"
                     % (n, nominal, prof.id.split("-")[0], nominal, opts.width))
        if abs(diff) > 0.005:
            lines.append("Path is %.2f mm %s than the belt (%.2f%%); teeth spaced at %.4f mm"
                         % (abs(diff), "longer" if diff > 0 else "shorter",
                            100.0 * abs(diff) / nominal, i["effective_pitch"]))
    else:
        lines.append("%d teeth, cut length %.1f mm" % (i["teeth"], i["pitch_length"]))
    if math.isfinite(i["min_radius"]):
        lines.append("Tightest bend: %.2f mm pitch radius (%.1f-tooth pulley equivalent)"
                     % (i["min_radius"], 2 * math.pi * i["min_radius"] / prof.pitch))
    return lines
