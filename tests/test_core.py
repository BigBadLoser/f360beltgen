import math
import random

import pytest

from BeltGen.core.belt import (DETAIL_SIMPLE, REF_BACK, REF_LAND, BeltError, BeltOptions,
                       generate_belt)
from BeltGen.core.geometry import Arc, Line, Vec, angle_between, loop_signed_area, sample_chain
from BeltGen.core.path import ArcPrim, CirclePrim, LinePrim, PathError, build_path
from BeltGen.core.profiles import GT2_2MM

from helpers import (assert_chain_closed, polyline_self_intersects, pulley_loop,
                     tangent_line)

PD20 = GT2_2MM.pitch_diameter(20)


# ---------------------------------------------------------------- geometry

def test_arc_from_three_points_direction():
    a = Arc.from_three_points(Vec(1, 0), Vec(0, 1), Vec(-1, 0))
    assert a.ccw and math.isclose(a.sweep, math.pi)
    b = Arc.from_three_points(Vec(1, 0), Vec(0, -1), Vec(-1, 0))
    assert not b.ccw and math.isclose(b.sweep, -math.pi)
    assert b.start.dist(Vec(1, 0)) < 1e-12 and b.end.dist(Vec(-1, 0)) < 1e-12


def test_arc_offset_and_reverse():
    a = Arc(Vec(0, 0), 5, 0, math.pi / 2)  # CCW, left = inside
    assert math.isclose(a.offset(1).radius, 4)
    assert math.isclose(a.reversed().offset(1).radius, 6)
    assert a.reversed().start.dist(a.end) < 1e-12


def test_signed_area_circle():
    c = Arc(Vec(3, 4), 2, 0, 2 * math.pi)
    assert math.isclose(loop_signed_area([c]), math.pi * 4)


# ---------------------------------------------------------------- profile

def test_gt2_tooth_shape():
    t = GT2_2MM.tooth
    segs = t.segments
    assert segs[0].start.dist(Vec(-t.base_width / 2, 0)) < 1e-9
    assert segs[-1].end.dist(Vec(t.base_width / 2, 0)) < 1e-9
    for a, b in zip(segs, segs[1:]):
        assert a.end.dist(b.start) < 1e-9
        assert angle_between(a.end_tangent(), b.start_tangent()) < 1e-6  # G1
    # Starts and ends tangent to the land.
    assert angle_between(segs[0].start_tangent(), Vec(1, 0)) < 1e-9
    assert angle_between(segs[-1].end_tangent(), Vec(1, 0)) < 1e-9
    lowest = min(p.y for p in sample_chain(segs))
    assert math.isclose(lowest, -0.75, abs_tol=1e-3)
    assert 1.4 < t.base_width < 1.55
    assert t.base_width < GT2_2MM.pitch


def test_pulley_diameters():
    assert math.isclose(GT2_2MM.pitch_diameter(20), 12.732, abs_tol=1e-3)
    assert math.isclose(GT2_2MM.outside_diameter(20), 12.224, abs_tol=1e-3)


# ---------------------------------------------------------------- path building

def stadium_prims(d=80.0, r=PD20 / 2):
    return [
        LinePrim(Vec(0, -r), Vec(d, -r)),
        CirclePrim(Vec(d, 0), r),
        LinePrim(Vec(d, r), Vec(0, r)),
        CirclePrim(Vec(0, 0), r),
    ]


def test_build_path_circles_and_lines():
    p = build_path(stadium_prims())
    assert p.closed
    assert math.isclose(p.length, 160 + math.pi * PD20, rel_tol=1e-9)
    assert math.isclose(p.length, 200.0, abs_tol=1e-9)


def test_build_path_shuffled_and_reversed():
    r = 5.0
    prims = [
        ArcPrim(Vec(0, r), Vec(-r, 0), Vec(0, -r)),        # left half, CCW
        LinePrim(Vec(30, r), Vec(0, r)),                    # top, reversed order
        LinePrim(Vec(0, -r), Vec(30, -r)),
        ArcPrim(Vec(30, r), Vec(30 + r, 0), Vec(30, -r)),  # drawn CW
    ]
    random.Random(1).shuffle(prims)
    p = build_path(prims)
    assert p.closed
    assert math.isclose(p.length, 60 + 2 * math.pi * r, rel_tol=1e-9)


def test_single_circle():
    p = build_path([CirclePrim(Vec(0, 0), 10)])
    assert p.closed and math.isclose(p.length, 2 * math.pi * 10)


def test_open_path():
    r = 6.0
    prims = [LinePrim(Vec(-50, r), Vec(0, r)),
             CirclePrim(Vec(0, 0), r),
             LinePrim(Vec(0, -r), Vec(-50, -r))]
    p = build_path(prims)
    assert not p.closed
    assert math.isclose(p.length, 100 + math.pi * r)


def test_corner_rejected():
    prims = [LinePrim(Vec(0, 0), Vec(10, 0)), LinePrim(Vec(10, 0), Vec(10, 10))]
    with pytest.raises(PathError, match="sharp corner"):
        build_path(prims)


def test_branch_rejected():
    prims = [LinePrim(Vec(0, 0), Vec(10, 0)), LinePrim(Vec(10, 0), Vec(20, 0)),
             LinePrim(Vec(10, 0), Vec(20, 0.0001))]
    with pytest.raises(PathError):
        build_path(prims)


def test_disconnected_rejected():
    prims = [LinePrim(Vec(0, 0), Vec(10, 0)), LinePrim(Vec(20, 0), Vec(30, 0))]
    with pytest.raises(PathError):
        build_path(prims)


def test_circle_with_wrong_touch_count():
    prims = [LinePrim(Vec(0, 6), Vec(50, 6)), CirclePrim(Vec(0, 0), 6)]
    with pytest.raises(PathError, match="touches 1"):
        build_path(prims)


# ---------------------------------------------------------------- belts

def check_belt(res):
    for loop in res.loops:
        assert_chain_closed(loop)
        pts = sample_chain(loop)
        assert not polyline_self_intersects(pts), "outline self-intersects"


def test_closed_belt_two_pulleys():
    p = build_path(stadium_prims())
    opts = BeltOptions(GT2_2MM, 6.0)
    res = generate_belt(p, opts)
    assert res.closed and res.teeth == 100
    assert math.isclose(res.info["effective_pitch"], 2.0, abs_tol=1e-9)
    check_belt(res)
    # Area: back band + land band + teeth.
    tooth_area = abs(loop_signed_area(GT2_2MM.tooth.segments + [
        Line(Vec(GT2_2MM.tooth.base_width / 2, 0), Vec(-GT2_2MM.tooth.base_width / 2, 0))]))
    band = 200.0 * (GT2_2MM.thickness - GT2_2MM.tooth_height)
    expected = band + 100 * tooth_area
    assert math.isclose(res.area(), expected, rel_tol=0.01)
    # Teeth point inwards: inner loop area is smaller than the land loop.
    inner = abs(loop_signed_area(res.loops[1]))
    land_area = abs(loop_signed_area(p.offset(GT2_2MM.pld).segments))
    assert inner < land_area


def test_teeth_outside_with_flip():
    p = build_path(stadium_prims())
    res = generate_belt(p, BeltOptions(GT2_2MM, 6.0, flip=True))
    check_belt(res)
    outer = abs(loop_signed_area(res.loops[1]))  # tooth side is now the outer loop
    back = abs(loop_signed_area(res.loops[0]))
    assert outer > back


def test_fitted_pitch_and_phase():
    p = build_path(stadium_prims(d=80.7))
    res = generate_belt(p, BeltOptions(GT2_2MM, 9.0, phase=0.37))
    assert res.teeth == 101
    assert math.isclose(res.info["effective_pitch"], 201.4 / 101)
    check_belt(res)


def test_serpentine_back_idler():
    """Typical printer layout: two 20T pulleys plus a smooth idler on the back."""
    r_idler = 5.0 + GT2_2MM.back_offset()  # 10 mm idler, belt back rides on it
    pulleys = [
        (Vec(0, 0), PD20 / 2, True),
        (Vec(120, 0), PD20 / 2, True),
        (Vec(60, -8), r_idler, False),  # pushes the lower run inwards
    ]
    # Path: pulley A -> idler -> pulley B -> back to A along the top.
    order = [pulleys[0], pulleys[2], pulleys[1]]
    p = build_path(pulley_loop(order))
    assert p.closed
    res = generate_belt(p, BeltOptions(GT2_2MM, 6.0))
    check_belt(res)
    assert res.teeth == int(round(res.info["pitch_length"] / 2.0))


def test_land_reference_matches_pitch():
    """Drawing at the pulley OD with REF_LAND gives the same belt as the PD."""
    p_pd = build_path(stadium_prims())
    p_od = build_path(stadium_prims(r=GT2_2MM.outside_diameter(20) / 2))
    a = generate_belt(p_pd, BeltOptions(GT2_2MM, 6.0))
    b = generate_belt(p_od, BeltOptions(GT2_2MM, 6.0, reference=REF_LAND))
    assert math.isclose(a.info["pitch_length"], b.info["pitch_length"], rel_tol=1e-9)
    assert a.teeth == b.teeth


def test_back_reference():
    p = build_path(stadium_prims(r=8.0))
    res = generate_belt(p, BeltOptions(GT2_2MM, 6.0, reference=REF_BACK))
    assert math.isclose(res.info["pitch_length"],
                        160 + 2 * math.pi * (8.0 - GT2_2MM.back_offset()))
    check_belt(res)


def test_open_belt():
    r = PD20 / 2
    prims = [LinePrim(Vec(-60, r), Vec(0, r)),
             CirclePrim(Vec(0, 0), r),
             LinePrim(Vec(0, -r), Vec(-60, -r))]
    res = generate_belt(build_path(prims), BeltOptions(GT2_2MM, 6.0))
    assert not res.closed and len(res.loops) == 1
    assert_chain_closed(res.loops[0])
    assert not polyline_self_intersects(sample_chain(res.loops[0]))
    # 120 + 20 (half wrap of 20T) = 140 mm -> 70 teeth fit exactly.
    assert res.teeth == 70


def test_open_belt_teeth_follow_wrap_side():
    r = PD20 / 2
    prims = [LinePrim(Vec(-60, r), Vec(0, r)), CirclePrim(Vec(0, 0), r),
             LinePrim(Vec(0, -r), Vec(-60, -r))]
    p = build_path(prims)
    res = generate_belt(p, BeltOptions(GT2_2MM, 6.0))
    # Path turns towards the pulley, so the teeth must face the pulley centre.
    pts = sample_chain(res.loops[0])
    closest = min(pt.length() for pt in pts)
    # Teeth are rigid: their base chord sits on the land arc, so the tip sinks
    # by the chord sagitta (~0.045 mm on a 20T pulley).
    w = GT2_2MM.tooth.base_width / 2
    r_land = r - GT2_2MM.pld
    sagitta = r_land - math.sqrt(r_land ** 2 - w ** 2)
    assert math.isclose(closest, r_land - sagitta - GT2_2MM.tooth_height, abs_tol=0.005)


def test_simplified_belt():
    res = generate_belt(build_path(stadium_prims()),
                        BeltOptions(GT2_2MM, 6.0, detail=DETAIL_SIMPLE))
    check_belt(res)
    assert math.isclose(res.area(), 200 * GT2_2MM.thickness, rel_tol=0.01)


def test_too_tight_bend():
    with pytest.raises(BeltError):
        generate_belt(build_path([CirclePrim(Vec(0, 0), 0.8)]), BeltOptions(GT2_2MM, 6.0))


def test_tangent_helper_sanity():
    p1, p2 = tangent_line(Vec(0, 0), 5, True, Vec(20, 0), 5, True)
    assert math.isclose(p1.y, -5) and math.isclose(p2.y, -5)
