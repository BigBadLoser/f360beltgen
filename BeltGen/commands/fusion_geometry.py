"""Bridge between Fusion 360 objects and the geometry core.

* reading the selected sketch curves into path primitives (sketch space, mm)
* turning belt outline loops into Fusion curves (cm) and building the solid
"""

import json
import math

import adsk.core
import adsk.fusion

from ..core.geometry import Vec
from ..core.path import ArcPrim, CirclePrim, LinePrim, PathError

CM_PER_MM = 0.1
MM_PER_CM = 10.0
ATTR_GROUP = "BeltGen"


# --------------------------------------------------------------------------
# Selection -> primitives
# --------------------------------------------------------------------------

def native(entity):
    """Return the native (non-proxy) object for an entity from a selection."""
    try:
        n = entity.nativeObject
        if n:
            return n
    except Exception:
        pass
    return entity


def _pt(p3d):
    if abs(p3d.z) > 1e-6:
        raise PathError("The belt path must lie in the sketch plane (3D sketch curves "
                        "are not supported).")
    return Vec(p3d.x * MM_PER_CM, p3d.y * MM_PER_CM)


def curve_to_prim(curve):
    line = adsk.fusion.SketchLine.cast(curve)
    if line:
        return LinePrim(_pt(line.startSketchPoint.geometry), _pt(line.endSketchPoint.geometry))
    circle = adsk.fusion.SketchCircle.cast(curve)
    if circle:
        return CirclePrim(_pt(circle.centerSketchPoint.geometry), circle.radius * MM_PER_CM)
    arc = adsk.fusion.SketchArc.cast(curve)
    if arc:
        ev = arc.geometry.evaluator
        ok, p0, p1 = ev.getParameterExtents()
        ok2, mid = ev.getPointAtParameter(0.5 * (p0 + p1))
        if not (ok and ok2):
            raise PathError("Could not evaluate a selected arc.")
        return ArcPrim(_pt(arc.startSketchPoint.geometry), _pt(mid),
                       _pt(arc.endSketchPoint.geometry))
    raise PathError("Unsupported curve type in the belt path: %s. Use lines, arcs and "
                    "circles." % curve.objectType.split("::")[-1])


def selected_curves(entities):
    """Native sketch curves from selection entities; checks they share a sketch."""
    curves = []
    sketch = None
    for ent in entities:
        curve = adsk.fusion.SketchCurve.cast(native(ent))
        if not curve:
            raise PathError("Only sketch curves can be used as the belt path.")
        if sketch is None:
            sketch = curve.parentSketch
        elif curve.parentSketch != sketch:
            raise PathError("All belt path curves must be in the same sketch.")
        if not any(curve == c for c in curves):
            curves.append(curve)
    return sketch, curves


def connected_curves(entity):
    """Curves end-connected to ``entity`` in its sketch, in the same context."""
    curve = adsk.fusion.SketchCurve.cast(entity)
    if not curve:
        return []
    occ = None
    try:
        occ = entity.assemblyContext
    except Exception:
        occ = None
    nat = adsk.fusion.SketchCurve.cast(native(entity))
    out = []
    try:
        coll = nat.parentSketch.findConnectedCurves(nat)
    except Exception:
        return []
    for c in coll:
        c = adsk.fusion.SketchCurve.cast(c)
        if not c:
            continue
        if occ:
            try:
                c = c.createForAssemblyContext(occ)
            except Exception:
                continue
        out.append(c)
    return out


# --------------------------------------------------------------------------
# Outline -> Fusion geometry
# --------------------------------------------------------------------------

def _p3(v, z=0.0):
    return adsk.core.Point3D.create(v.x * CM_PER_MM, v.y * CM_PER_MM, z)


def clean_loop(loop, min_len=1e-4):
    """Drop degenerate segments (the gaps are closed by snapping on output)."""
    out = [s for s in loop if s.length >= min_len]
    return out or list(loop)


def loop_to_curves(loop, z=0.0):
    """Fusion Curve3D objects for a closed loop; consecutive ends are snapped."""
    loop = clean_loop(loop)
    if len(loop) == 1 and loop[0].kind == "arc" and abs(abs(loop[0].sweep) - 2 * math.pi) < 1e-9:
        a = loop[0]
        return [adsk.core.Circle3D.createByCenter(
            _p3(a.center, z), adsk.core.Vector3D.create(0, 0, 1), a.radius * CM_PER_MM)]
    curves = []
    first = loop[0].start
    prev = first
    n = len(loop)
    for i, seg in enumerate(loop):
        start = prev
        end = first if i == n - 1 else seg.end
        if seg.kind == "line":
            curves.append(adsk.core.Line3D.create(_p3(start, z), _p3(end, z)))
        else:
            curves.append(adsk.core.Arc3D.createByThreePoints(
                _p3(start, z), _p3(seg.mid(), z), _p3(end, z)))
        prev = end
    return curves


def outline_face(loops, z):
    """Temporary planar face body bounded by the given loops."""
    tbm = adsk.fusion.TemporaryBRepManager.get()
    wires = []
    for loop in loops:
        wire, _edge_map = tbm.createWireFromCurves(loop_to_curves(loop, z))
        if not wire:
            raise RuntimeError("Fusion could not build a wire from the belt outline.")
        wires.append(wire)
    face = tbm.createFaceFromPlanarWires(wires)
    if not face:
        raise RuntimeError("Fusion could not build a face from the belt outline.")
    return face


def draw_sketch(comp, loops, name):
    """Optional: draw the outline into a sketch on the component's XY plane."""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = name
    sk.isComputeDeferred = True
    try:
        lines = sk.sketchCurves.sketchLines
        arcs = sk.sketchCurves.sketchArcs
        circles = sk.sketchCurves.sketchCircles
        for loop in loops:
            for c in loop_to_curves(loop, 0.0):
                if isinstance(c, adsk.core.Line3D):
                    lines.addByTwoPoints(c.startPoint, c.endPoint)
                elif isinstance(c, adsk.core.Circle3D):
                    circles.addByCenterRadius(c.center, c.radius)
                else:
                    ev = c.evaluator
                    ok, p0, p1 = ev.getParameterExtents()
                    ok, mid = ev.getPointAtParameter(0.5 * (p0 + p1))
                    ok, sp, ep = ev.getEndPoints()
                    arcs.addByThreePoints(sp, mid, ep)
    finally:
        sk.isComputeDeferred = False
    return sk


ALIGN_CENTER = "center"
ALIGN_POSITIVE = "positive"
ALIGN_NEGATIVE = "negative"


def _apply_appearance(body):
    app = adsk.core.Application.get()
    candidates = ["Rubber - Black", "Rubber - Soft", "Plastic - Matte (Black)",
                  "Plastic - Glossy (Black)"]
    try:
        libs = app.materialLibraries
        for lib_name in ("Fusion Appearance Library", "Fusion 360 Appearance Library"):
            lib = libs.itemByName(lib_name)
            if not lib:
                continue
            for n in candidates:
                a = lib.appearances.itemByName(n)
                if a:
                    body.appearance = a
                    return
    except Exception:
        pass


def create_belt_body(design, sketch, result, width_mm, align, name, settings,
                     with_sketch=False):
    """Create a new component holding the belt solid.

    The component's occurrence is placed with the path sketch's transform, so
    sketch coordinates map 1:1 onto the component's XY plane.
    """
    parent = sketch.parentComponent
    occ = parent.occurrences.addNewComponent(sketch.transform)
    comp = occ.component
    comp.name = name

    width = width_mm * CM_PER_MM
    if align == ALIGN_CENTER:
        z0 = -width / 2.0
    elif align == ALIGN_NEGATIVE:
        z0 = -width
    else:
        z0 = 0.0

    face_body = outline_face(result.loops, z0)
    parametric = design.designType == adsk.fusion.DesignTypes.ParametricDesignType

    base = None
    if parametric:
        base = comp.features.baseFeatures.add()
        base.startEdit()
    try:
        surf = comp.bRepBodies.add(face_body, base) if base else comp.bRepBodies.add(face_body)
        face = surf.faces.item(0)
        ok, normal = face.evaluator.getNormalAtPoint(face.pointOnFace)
        direction = (adsk.fusion.ExtentDirections.PositiveExtentDirection
                     if (not ok or normal.z >= 0)
                     else adsk.fusion.ExtentDirections.NegativeExtentDirection)
        extrudes = comp.features.extrudeFeatures
        ext_in = extrudes.createInput(face, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ext_in.setOneSideExtent(
            adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByReal(width)),
            direction)
        if base:
            ext_in.baseFeature = base
        extrudes.add(ext_in)
        try:
            surf.deleteMe()
        except Exception:
            surf.isLightBulbOn = False
    finally:
        if base:
            base.finishEdit()

    if base:
        base.name = "Belt"
    body = None
    if comp.bRepBodies.count:
        body = comp.bRepBodies.item(0)
        for i in range(comp.bRepBodies.count):
            b = comp.bRepBodies.item(i)
            if b.isSolid:
                body = b
                break
        body.name = name
        _apply_appearance(body)

    if with_sketch:
        draw_sketch(comp, result.loops, "Belt outline")

    try:
        comp.attributes.add(ATTR_GROUP, "settings", json.dumps(settings))
    except Exception:
        pass
    return occ, body
