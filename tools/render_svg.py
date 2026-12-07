"""Render a sample belt layout to SVG (development aid, no Fusion needed).

    python tools/render_svg.py out.svg

Draws a two-pulley + back-idler closed loop and an open belt so the tooth
geometry and wrapping can be inspected in a browser.
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "tests"))

from BeltGen.core.belt import BeltOptions, generate_belt  # noqa: E402
from BeltGen.core.geometry import Vec  # noqa: E402
from BeltGen.core.path import CirclePrim, LinePrim, build_path  # noqa: E402
from BeltGen.core.profiles import GT2_2MM  # noqa: E402
from helpers import pulley_loop  # noqa: E402


def seg_path_d(loop, scale, ox, oy):
    def P(p):
        return "%.4f %.4f" % ((p.x - ox) * scale, -(p.y - oy) * scale)

    d = ["M " + P(loop[0].start)]
    for s in loop:
        if s.kind == "line":
            d.append("L " + P(s.end))
        else:
            r = s.radius * scale
            large = 1 if abs(s.sweep) > math.pi else 0
            # SVG y axis is flipped, so CCW in model space is sweep-flag 0.
            sweep = 0 if s.sweep > 0 else 1
            if abs(abs(s.sweep) - 2 * math.pi) < 1e-9:
                m = s.point_at(s.length / 2)
                d.append("A %.4f %.4f 0 1 %d %s" % (r, r, sweep, P(m)))
            d.append("A %.4f %.4f 0 %d %d %s" % (r, r, large, sweep, P(s.end)))
    d.append("Z")
    return " ".join(d)


def render(results_with_circles, scale, bbox):
    (x0, y0, x1, y1) = bbox
    w = (x1 - x0) * scale
    h = (y1 - y0) * scale
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
           'viewBox="0 0 %.1f %.1f" style="background:#fff">' % (w, h, w, h)]
    for res, circles in results_with_circles:
        for c, r in circles:
            out.append('<circle cx="%.3f" cy="%.3f" r="%.3f" fill="#dde3ea" stroke="#7a8796" '
                       'stroke-width="1"/>' % ((c.x - x0) * scale, -(c.y - y1) * scale, r * scale))
        d = " ".join(seg_path_d(l, scale, x0, y1) for l in res.loops)
        out.append('<path d="%s" fill="#222" fill-rule="evenodd" stroke="#e4572e" '
                   'stroke-width="0.6"/>' % d)
        pp = res.pitch_path
        out.append('<path d="%s" fill="none" stroke="#2e86de" stroke-width="0.8" '
                   'stroke-dasharray="4 3"/>' % seg_path_d(pp.segments, scale, x0, y1)[:-2])
    out.append("</svg>")
    return "\n".join(out)


def main(argv):
    out_dir = argv[1] if len(argv) > 1 else "."
    r20 = GT2_2MM.pitch_diameter(20) / 2
    r_idler = 5.0 + GT2_2MM.back_offset()
    layout = [(Vec(0, 0), r20, True), (Vec(60, -8), r_idler, False), (Vec(120, 0), r20, True)]
    res = generate_belt(build_path(pulley_loop(layout)), BeltOptions(GT2_2MM, 6.0))
    circles = [(Vec(0, 0), GT2_2MM.outside_diameter(20) / 2), (Vec(60, -8), 5.0),
               (Vec(120, 0), GT2_2MM.outside_diameter(20) / 2)]

    # Zoomed detail: pulley A wrap and idler.
    with open(os.path.join(out_dir, "belt_overview.svg"), "w") as f:
        f.write(render([(res, circles)], 8, (-10, -16, 130, 10)))
    with open(os.path.join(out_dir, "belt_detail_pulley.svg"), "w") as f:
        f.write(render([(res, circles)], 60, (-9, -9, 9, 9)))
    with open(os.path.join(out_dir, "belt_detail_idler.svg"), "w") as f:
        f.write(render([(res, circles)], 60, (50, -14, 70, 0)))

    open_prims = [LinePrim(Vec(-30, r20), Vec(0, r20)), CirclePrim(Vec(0, 0), r20),
                  LinePrim(Vec(0, -r20), Vec(-30, -r20))]
    ores = generate_belt(build_path(open_prims), BeltOptions(GT2_2MM, 6.0, phase=0.6))
    with open(os.path.join(out_dir, "belt_open.svg"), "w") as f:
        f.write(render([(ores, [(Vec(0, 0), GT2_2MM.outside_diameter(20) / 2)])], 25,
                       (-32, -9, 9, 9)))
    print("closed: %d teeth, open: %d teeth" % (res.teeth, ores.teeth))


if __name__ == "__main__":
    main(sys.argv)
