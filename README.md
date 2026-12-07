# BeltGen: timing belts on a path for Autodesk Fusion

BeltGen is a Fusion add-in that turns a sketch path into a solid timing belt
with real teeth. It's written for 3D-printer CAD (CoreXY/Cartesian belt runs,
Z-sync loops, reduction drives).

* **GT2 2 mm** profile built in, with **6 mm** and **9 mm** width presets (or any custom width).
* Closed loops and open (clamped) belts.
* Works with an untrimmed sketch. Pulley circles joined by tangent lines are
  enough; BeltGen works out which part of each circle the belt wraps.
* Teeth go inside the loop by default and can be flipped. Smooth back-side
  idlers (serpentine runs) are supported.
* Reports tooth count, the closed-loop belt to order (e.g. `GT2-400-6`), how far
  the path length is from that belt, and the tightest bend.
* Each belt is created as its own component, named e.g. `GT2-2mm belt 6mm 200T closed 400mm`.
* Optional lightweight mode (no teeth) for big assemblies.
* Profiles are data-driven, so more belt types can be added later (see below).

## Install

1. Download or clone this repository.
2. In Fusion: **Utilities → Add-Ins → Scripts and Add-Ins** (Shift+S), select the
   **Add-Ins** tab, click the green **+** and pick the `BeltGen` folder (the one
   that contains `BeltGen.manifest`).
3. Select **BeltGen** and click **Run**. Tick *Run on Startup* to keep it.

Alternatively, copy the `BeltGen` folder into your Fusion add-ins folder:

* Windows: `%appdata%\Autodesk\Autodesk Fusion 360\API\AddIns`
* macOS: `~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns`

The command appears as **SOLID → CREATE → Belt on Path**.

## Usage

1. Sketch the belt path in one sketch: pulley/idler circles plus tangent lines,
   or a trimmed chain of lines and arcs. The path must be tangent-continuous:
   no sharp corners.
2. Run **Belt on Path** and pick the path curves. With *Chain select* on, curves
   connected end to end are added for you. Circles are not end-connected, so
   click them as well.
3. Choose the profile, width and options. The info box shows tooth count,
   belt length and any problem with the path.
4. Click **OK**.

### Options

| Option | Meaning |
|---|---|
| **Path is the** | Which line of the belt your sketch describes (see below). |
| **Flip tooth side** | Closed loops: teeth inside by default. Open belts: teeth face the side the path wraps around. |
| **Placement** | Belt width centred on the sketch plane, or entirely above or below it. |
| **Tooth offset** | Slides the teeth along the belt, e.g. to line them up with a pulley model. |
| **Detail** | *Full teeth*, or *Simplified*: a smooth band from tooth tips to back, much lighter for long belts. |
| Advanced → **Belt thickness** | Overall belt height. Defaults to 1.38 mm (typical printer GT2); genuine Gates 2MGT is 1.52 mm. |
| Advanced → **Create outline sketch** | Also writes the belt cross-section into a sketch in the belt component. |
| Advanced → **Preview** | Live preview; turn it off if the dialog gets sluggish on very long belts. |

### Drawing the path: which diameter?

Belts are measured at their **pitch line**, the tensile cord inside the belt.
For GT2 2 mm the pitch line is 0.254 mm outside the tooth land, and the belt
back is 0.376 mm outside the pitch line (with 1.38 mm thickness).

The most accurate approach, especially with mixed pulleys and idlers, is to
draw every circle at its pitch diameter and use **Path is the → Pitch line**:

| Pulley / idler | Pitch diameter to draw |
|---|---|
| Toothed pulley or toothed idler, N teeth | N × 2 / π (table below) |
| Smooth idler with the belt **back** on it | idler OD + 0.752 mm |
| Smooth idler with the **teeth** on it | idler OD + 2.008 mm |

| GT2 pulley | Pitch Ø (mm) | Outside Ø (mm) |
|---|---|---|
| 16T | 10.19 | 9.68 |
| 20T | 12.73 | 12.22 |
| 24T | 15.28 | 14.77 |
| 30T | 19.10 | 18.59 |
| 32T | 20.37 | 19.86 |
| 36T | 22.92 | 22.41 |
| 40T | 25.46 | 24.96 |
| 60T | 38.20 | 37.69 |

If all your circles share one kind of reference, you can draw directly on the
hardware instead:

* *Tooth land*: circles at the toothed pulleys' outside diameter.
* *Tooth tips*: circles at the OD of smooth idlers running on the teeth.
* *Belt back*: circles at the OD of smooth idlers running on the belt back.

## Geometry notes

* GT2 tooth: tip R0.555, flanks R1.0 (centres on the land line, 0.40 mm across
  the tooth axis), root fillets R0.15, tooth height 0.75 mm, PLD 0.254 mm.
  That gives a 1.48 mm tooth base and a 0.52 mm land at 2 mm pitch.
* Teeth are placed rigidly. Each tooth's base chord sits on the land, so teeth
  do not deform around small pulleys; between teeth the land follows the exact
  offset curve.
* **Closed loops** always get a whole number of teeth (`round(length / pitch)`),
  spaced evenly. If the path is not an exact multiple of the pitch, the info box
  shows the difference, i.e. how far your tensioner has to move.
* **Open belts** use the exact pitch from the start of the path; only whole teeth
  are generated and the ends are cut square.

## Limitations

* The path must be planar and in a single sketch: lines, arcs and circles only.
* Belts are not linked to the sketch. After moving a pulley, delete the belt and
  run the command again.
* Each circle must touch exactly two path end points. Branching or disconnected
  paths are rejected with an explanation.

## Adding more belt profiles

Profiles live in [`BeltGen/core/profiles.py`](BeltGen/core/profiles.py). A
profile is pitch, PLD, thickness, preset widths and a tooth builder:

```python
GT3_3MM = BeltProfile(
    pid="GT3-3mm", name="GT2/GT3 3 mm pitch", pitch=3.0, pld=0.381, thickness=2.41,
    widths=(6.0, 9.0, 15.0),
    tooth=GTTooth(height=1.14, r_tip=..., r_flank=..., b=..., r_root=...),
)
PROFILES = [GT2_2MM, GT3_3MM]
```

`GTTooth` covers the round GT family. `TrapezoidTooth` is a starting point for
MXL/XL/T-series. Any builder that returns a tangent-continuous chain from
`(-base/2, 0)` to `(+base/2, 0)` with the tooth towards −v will work.

## Development

The geometry core (`BeltGen/core`) is plain Python with no Fusion dependency:

```bash
python -m pytest tests
```

```bash
python tools/render_svg.py /some/output/dir   # SVG renders of sample belts
```

```bash
python tools/make_icons.py                    # regenerate toolbar icons
```

`tests/test_fusion_bridge.py` exercises the Fusion-facing conversion code
against a small fake `adsk` module. Fusion API behaviour itself can only be
verified inside Fusion.
