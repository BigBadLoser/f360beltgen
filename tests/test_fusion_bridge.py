"""Smoke tests for the Fusion bridge using a minimal fake ``adsk`` module.

These cannot prove the real Fusion API behaves as expected, but they exercise
the conversion logic (selection -> path primitives, outline -> Fusion curves)
and catch Python-level mistakes without Fusion installed.
"""

import importlib
import math
import os
import sys
import types

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..")


# ----------------------------------------------------------------- fake adsk

class _P:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z

    @staticmethod
    def create(x=0.0, y=0.0, z=0.0):
        return _P(x, y, z)

    def distanceTo(self, o):
        return math.sqrt((self.x - o.x) ** 2 + (self.y - o.y) ** 2 + (self.z - o.z) ** 2)


class _Line3D:
    def __init__(self, a, b):
        self.startPoint, self.endPoint = a, b

    @staticmethod
    def create(a, b):
        return _Line3D(a, b)

    def ends(self):
        return self.startPoint, self.endPoint


class _Arc3D:
    def __init__(self, a, m, b):
        self.a, self.m, self.b = a, m, b

    @staticmethod
    def createByThreePoints(a, m, b):
        return _Arc3D(a, m, b)

    def ends(self):
        return self.a, self.b


class _Circle3D:
    def __init__(self, c, n, r):
        self.center, self.radius = c, r

    @staticmethod
    def createByCenter(c, n, r):
        return _Circle3D(c, n, r)


class _TBM:
    calls = []

    @staticmethod
    def get():
        return _TBM()

    def createWireFromCurves(self, curves):
        if len(curves) > 1:
            for c1, c2 in zip(curves, curves[1:] + curves[:1]):
                assert c1.ends()[1].distanceTo(c2.ends()[0]) < 1e-12, "wire not connected"
        _TBM.calls.append(len(curves))
        return ("wire", len(curves)), []

    def createFaceFromPlanarWires(self, wires):
        return ("face", wires)


class _Castable:
    @classmethod
    def cast(cls, obj):
        return obj if isinstance(obj, cls) else None


class _SketchCurve(_Castable):
    pass


class _SketchPoint:
    def __init__(self, x, y, z=0.0):
        self.geometry = _P(x, y, z)


class _SketchLine(_SketchCurve):
    objectType = "adsk::fusion::SketchLine"

    def __init__(self, a, b):
        self.startSketchPoint = _SketchPoint(*a)
        self.endSketchPoint = _SketchPoint(*b)


class _SketchCircle(_SketchCurve):
    objectType = "adsk::fusion::SketchCircle"

    def __init__(self, c, r):
        self.centerSketchPoint = _SketchPoint(*c)
        self.radius = r


class _Evaluator:
    def __init__(self, c, r, a0, a1):
        self.c, self.r, self.a0, self.a1 = c, r, a0, a1

    def getParameterExtents(self):
        return True, self.a0, self.a1

    def getPointAtParameter(self, t):
        return True, _P(self.c[0] + self.r * math.cos(t), self.c[1] + self.r * math.sin(t), 0)


class _ArcGeom:
    def __init__(self, ev):
        self.evaluator = ev


class _SketchArc(_SketchCurve):
    objectType = "adsk::fusion::SketchArc"

    def __init__(self, c, r, a0, a1):
        # Fusion stores sketch arcs CCW from start to end.
        self.startSketchPoint = _SketchPoint(c[0] + r * math.cos(a0), c[1] + r * math.sin(a0))
        self.endSketchPoint = _SketchPoint(c[0] + r * math.cos(a1), c[1] + r * math.sin(a1))
        self.geometry = _ArcGeom(_Evaluator(c, r, a0, a1))


class _SketchEllipse(_SketchCurve):
    objectType = "adsk::fusion::SketchEllipse"


@pytest.fixture(scope="module")
def fg():
    core = types.ModuleType("adsk.core")
    core.Point3D = _P
    core.Vector3D = types.SimpleNamespace(create=lambda x, y, z: (x, y, z))
    core.Line3D = _Line3D
    core.Arc3D = _Arc3D
    core.Circle3D = _Circle3D
    fusion = types.ModuleType("adsk.fusion")
    fusion.TemporaryBRepManager = _TBM
    fusion.SketchCurve = _SketchCurve
    fusion.SketchLine = _SketchLine
    fusion.SketchArc = _SketchArc
    fusion.SketchCircle = _SketchCircle
    adsk = types.ModuleType("adsk")
    adsk.core, adsk.fusion = core, fusion
    saved = {k: sys.modules.get(k) for k in ("adsk", "adsk.core", "adsk.fusion")}
    sys.modules.update({"adsk": adsk, "adsk.core": core, "adsk.fusion": fusion})

    try:
        yield importlib.import_module("BeltGen.commands.fusion_geometry")
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def test_sketch_curves_to_belt_to_wires(fg):
    from BeltGen.core.belt import BeltOptions, generate_belt
    from BeltGen.core.path import build_path
    from BeltGen.core.profiles import GT2_2MM

    r = GT2_2MM.pitch_diameter(20) / 2 / 10.0  # cm
    curves = [
        _SketchLine((0, -r), (8.0, -r)),
        _SketchArc((8.0, 0), r, -math.pi / 2, math.pi / 2),
        _SketchLine((8.0, r), (0, r)),
        _SketchCircle((0, 0), r),
    ]
    prims = [fg.curve_to_prim(c) for c in curves]
    path = build_path(prims)
    assert path.closed and math.isclose(path.length, 200.0, rel_tol=1e-9)

    res = generate_belt(path, BeltOptions(GT2_2MM, 6.0))
    _TBM.calls.clear()
    face = fg.outline_face(res.loops, -0.3)
    assert face[0] == "face" and len(_TBM.calls) == 2
    curves_out = fg.loop_to_curves(res.loops[1], 0.0)
    assert all(abs(c.ends()[0].z) < 1e-12 for c in curves_out)
    # Output is in cm: the inner (tooth) loop stays within the pitch circle area.
    xs = [c.ends()[0].x for c in curves_out]
    assert -1.0 < min(xs) < 0 and 8.0 < max(xs) < 9.0


def test_single_circle_loop_uses_circle3d(fg):
    from BeltGen.core.geometry import Arc, Vec
    loop = [Arc(Vec(0, 0), 10.0, 0.0, 2 * math.pi)]
    out = fg.loop_to_curves(loop, 0.0)
    assert len(out) == 1 and isinstance(out[0], _Circle3D)
    assert math.isclose(out[0].radius, 1.0)


def test_unsupported_curve(fg):
    from BeltGen.core.path import PathError
    with pytest.raises(PathError, match="SketchEllipse"):
        fg.curve_to_prim(_SketchEllipse())


def test_non_planar_rejected(fg):
    from BeltGen.core.path import PathError
    with pytest.raises(PathError):
        fg.curve_to_prim(_SketchLine((0, 0, 0), (1, 0, 0.5)))
