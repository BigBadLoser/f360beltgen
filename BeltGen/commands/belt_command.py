"""'Belt on Path' command: UI, event handlers and orchestration."""

import os
import traceback

import adsk.core
import adsk.fusion

from ..core import belt as beltcore
from ..core.path import PathError, build_path
from ..core.profiles import PROFILES
from . import fusion_geometry as fg

CMD_ID = "BeltGen_BeltOnPath"
CMD_NAME = "Belt on Path"
CMD_TOOLTIP = ("Generate a timing belt (GT2 and more) along a sketch path: lines, arcs "
               "and pulley circles joined by tangent lines.")
WORKSPACE_ID = "FusionSolidEnvironment"
PANEL_ID = "SolidCreatePanel"
RESOURCES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         "resources", "BeltOnPath")

CUSTOM = "Custom"

REFERENCE_ITEMS = [
    ("Pitch line (pulley pitch diameter)", beltcore.REF_PITCH),
    ("Tooth land (toothed pulley OD)", beltcore.REF_LAND),
    ("Tooth tips (smooth idler, tooth side)", beltcore.REF_TIPS),
    ("Belt back (smooth idler, back side)", beltcore.REF_BACK),
]
ALIGN_ITEMS = [
    ("Centered on sketch plane", fg.ALIGN_CENTER),
    ("Above sketch plane", fg.ALIGN_POSITIVE),
    ("Below sketch plane", fg.ALIGN_NEGATIVE),
]
DETAIL_ITEMS = [
    ("Full teeth", beltcore.DETAIL_FULL),
    ("Simplified (no teeth, lightweight)", beltcore.DETAIL_SIMPLE),
]

_handlers = []      # keep event handlers alive
_state = {}         # per-command-session state
_last = {           # settings remembered between invocations (this Fusion session)
    "profile": PROFILES[0].id,
    "width": PROFILES[0].widths[0],
    "custom_width": 6.0,
    "reference": beltcore.REF_PITCH,
    "flip": False,
    "align": fg.ALIGN_CENTER,
    "phase": 0.0,
    "detail": beltcore.DETAIL_FULL,
    "thickness": None,
    "sketch": False,
    "preview": True,
    "chain": True,
}


def _app():
    return adsk.core.Application.get()


def _ui():
    return _app().userInterface


# --------------------------------------------------------------------------
# Registration
# --------------------------------------------------------------------------

def start():
    ui = _ui()
    cmd_def = ui.commandDefinitions.itemById(CMD_ID)
    if cmd_def:
        cmd_def.deleteMe()
    cmd_def = ui.commandDefinitions.addButtonDefinition(CMD_ID, CMD_NAME, CMD_TOOLTIP, RESOURCES)
    handler = _CommandCreatedHandler()
    cmd_def.commandCreated.add(handler)
    _handlers.append(handler)

    ws = ui.workspaces.itemById(WORKSPACE_ID)
    panel = ws.toolbarPanels.itemById(PANEL_ID) if ws else None
    if panel and not panel.controls.itemById(CMD_ID):
        panel.controls.addCommand(cmd_def)


def stop():
    ui = _ui()
    ws = ui.workspaces.itemById(WORKSPACE_ID)
    panel = ws.toolbarPanels.itemById(PANEL_ID) if ws else None
    if panel:
        ctrl = panel.controls.itemById(CMD_ID)
        if ctrl:
            ctrl.deleteMe()
    cmd_def = ui.commandDefinitions.itemById(CMD_ID)
    if cmd_def:
        cmd_def.deleteMe()
    del _handlers[:]


# --------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------

def _profile_by_index(i):
    return PROFILES[max(0, min(i, len(PROFILES) - 1))]


def _selected_index(dropdown):
    item = dropdown.selectedItem
    return item.index if item else 0


def _fill_widths(dropdown, profile, selected_width):
    dropdown.listItems.clear()
    matched = False
    for w in profile.widths:
        sel = abs(w - selected_width) < 1e-6
        matched = matched or sel
        dropdown.listItems.add("%g mm" % w, sel)
    dropdown.listItems.add(CUSTOM, not matched)


def _inp(id_):
    return _state["inputs"][id_]


def _read_settings():
    prof = _profile_by_index(_selected_index(_inp("profile")))
    wdd = _inp("width")
    item = wdd.selectedItem
    if item is None or item.name == CUSTOM:
        width = _inp("custom_width").value * fg.MM_PER_CM
    else:
        width = prof.widths[item.index]
    return {
        "profile": prof.id,
        "width": width,
        "custom_width": _inp("custom_width").value * fg.MM_PER_CM,
        "reference": REFERENCE_ITEMS[_selected_index(_inp("reference"))][1],
        "flip": _inp("flip").value,
        "align": ALIGN_ITEMS[_selected_index(_inp("align"))][1],
        "phase": _inp("phase").value * fg.MM_PER_CM,
        "detail": DETAIL_ITEMS[_selected_index(_inp("detail"))][1],
        "thickness": _inp("thickness").value * fg.MM_PER_CM,
        "sketch": _inp("sketch").value,
        "preview": _inp("preview").value,
        "chain": _inp("chain").value,
    }


def _selection_entities():
    sel = _inp("path")
    return [sel.selection(i).entity for i in range(sel.selectionCount)]


def _compute(settings):
    """Build the belt outline from the current selection. Returns (sketch, result, opts)."""
    entities = _selection_entities()
    if not entities:
        raise PathError("Select the sketch curves of the belt path.")
    sketch, curves = fg.selected_curves(entities)
    prims = [fg.curve_to_prim(c) for c in curves]
    path = build_path(prims)
    prof = next(p for p in PROFILES if p.id == settings["profile"])
    opts = beltcore.BeltOptions(
        prof, settings["width"], thickness=settings["thickness"],
        reference=settings["reference"], flip=settings["flip"],
        phase=settings["phase"], detail=settings["detail"])
    result = beltcore.generate_belt(path, opts)
    return sketch, result, opts


def _belt_name(result, opts):
    i = result.info
    base = "%s belt %gmm" % (opts.profile.id, opts.width)
    if i["closed"]:
        return "%s %dT closed %gmm" % (base, i["teeth"], i["teeth"] * opts.profile.pitch)
    return "%s open %.0fmm" % (base, i["pitch_length"])


def _build(settings):
    design = adsk.fusion.Design.cast(_app().activeProduct)
    if not design:
        raise RuntimeError("No active Fusion design.")
    sketch, result, opts = _compute(settings)
    stored = dict(settings)
    stored["teeth"] = result.info.get("teeth")
    stored["pitch_length"] = result.info.get("pitch_length")
    return fg.create_belt_body(design, sketch, result, opts.width, settings["align"],
                               _belt_name(result, opts), stored,
                               with_sketch=settings["sketch"])


def _update_info():
    box = _inp("info")
    try:
        settings = _read_settings()
        _sketch, result, opts = _compute(settings)
        lines = beltcore.describe(result, opts)
        box.formattedText = "<br>".join(lines)
        _state["valid"] = True
    except (PathError, beltcore.BeltError, ValueError) as e:
        box.formattedText = '<span style="color:#c0392b">%s</span>' % _escape(str(e))
        _state["valid"] = False
    except Exception:
        box.formattedText = '<span style="color:#c0392b">Unexpected error:<br>%s</span>' % (
            _escape(traceback.format_exc(limit=3)))
        _state["valid"] = False


def _escape(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\n", "<br>")


def _expand_chain():
    """Add curves end-connected to newly selected ones (chain selection)."""
    sel = _inp("path")
    current = _selection_entities()
    previous = _state.get("prev_sel", [])
    new = [e for e in current if not any(e == p for p in previous)]
    if _inp("chain").value and new and not _state.get("adding"):
        _state["adding"] = True
        try:
            for ent in new:
                for c in fg.connected_curves(ent):
                    if not any(c == e for e in current):
                        try:
                            sel.addSelection(c)
                            current.append(c)
                        except Exception:
                            pass
        finally:
            _state["adding"] = False
    _state["prev_sel"] = _selection_entities()


# --------------------------------------------------------------------------
# Event handlers
# --------------------------------------------------------------------------

class _CommandCreatedHandler(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            cmd = args.command
            inputs = cmd.commandInputs
            s = _last
            ins = {}

            sel = inputs.addSelectionInput("path", "Belt path", "Select the belt path curves")
            sel.addSelectionFilter("SketchCurves")
            sel.setSelectionLimits(1, 0)
            sel.tooltip = "Lines, arcs and circles of one sketch forming a tangent-continuous path."
            ins["path"] = sel

            ins["chain"] = inputs.addBoolValueInput("chain", "Chain select", True, "", s["chain"])
            ins["chain"].tooltip = "Also select curves connected end-to-end to the picked curve."

            prof_dd = inputs.addDropDownCommandInput(
                "profile", "Profile", adsk.core.DropDownStyles.TextListDropDownStyle)
            for p in PROFILES:
                prof_dd.listItems.add(p.name, p.id == s["profile"])
            ins["profile"] = prof_dd
            prof = next((p for p in PROFILES if p.id == s["profile"]), PROFILES[0])

            wdd = inputs.addDropDownCommandInput(
                "width", "Width", adsk.core.DropDownStyles.TextListDropDownStyle)
            _fill_widths(wdd, prof, s["width"])
            ins["width"] = wdd
            cw = inputs.addValueInput("custom_width", "Custom width", "mm",
                                      adsk.core.ValueInput.createByReal(s["custom_width"] * fg.CM_PER_MM))
            cw.isVisible = wdd.selectedItem is not None and wdd.selectedItem.name == CUSTOM
            ins["custom_width"] = cw

            ref = inputs.addDropDownCommandInput(
                "reference", "Path is the", adsk.core.DropDownStyles.TextListDropDownStyle)
            for label, key in REFERENCE_ITEMS:
                ref.listItems.add(label, key == s["reference"])
            ref.tooltip = "Which line of the belt your sketch path describes."
            ref.tooltipDescription = (
                "Pitch line: draw pulleys at their pitch diameter (teeth x pitch / pi). "
                "Most accurate when mixing pulleys and idlers.<br>"
                "Tooth land: draw toothed pulleys at their outside diameter.<br>"
                "Tooth tips: draw smooth idlers that run on the toothed side.<br>"
                "Belt back: draw smooth idlers that run on the back of the belt.")
            ins["reference"] = ref

            ins["flip"] = inputs.addBoolValueInput("flip", "Flip tooth side", True, "", s["flip"])
            ins["flip"].tooltip = ("Closed loops get teeth on the inside by default; open belts "
                                   "on the side the path wraps around.")

            al = inputs.addDropDownCommandInput(
                "align", "Placement", adsk.core.DropDownStyles.TextListDropDownStyle)
            for label, key in ALIGN_ITEMS:
                al.listItems.add(label, key == s["align"])
            ins["align"] = al

            ins["phase"] = inputs.addValueInput(
                "phase", "Tooth offset", "mm", adsk.core.ValueInput.createByReal(s["phase"] * fg.CM_PER_MM))
            ins["phase"].tooltip = "Slide the teeth along the belt, e.g. to mesh with a pulley model."

            det = inputs.addDropDownCommandInput(
                "detail", "Detail", adsk.core.DropDownStyles.TextListDropDownStyle)
            for label, key in DETAIL_ITEMS:
                det.listItems.add(label, key == s["detail"])
            ins["detail"] = det

            grp = inputs.addGroupCommandInput("advanced", "Advanced")
            grp.isExpanded = False
            gi = grp.children
            thick = s["thickness"] if s["thickness"] else prof.thickness
            ins["thickness"] = gi.addValueInput(
                "thickness", "Belt thickness", "mm", adsk.core.ValueInput.createByReal(thick * fg.CM_PER_MM))
            ins["thickness"].tooltip = "Overall belt height, tooth tip to back."
            ins["sketch"] = gi.addBoolValueInput("sketch", "Create outline sketch", True, "", s["sketch"])
            ins["preview"] = gi.addBoolValueInput("preview", "Preview", True, "", s["preview"])
            ins["preview"].tooltip = "Turn off for very long belts if the dialog feels slow."

            ins["info"] = inputs.addTextBoxCommandInput("info", "", "Select the belt path.", 5, True)
            ins["info"].isFullWidth = True

            _state.clear()
            _state["inputs"] = ins
            _state["prev_sel"] = []
            _state["valid"] = False

            for cls, event in ((_InputChangedHandler, cmd.inputChanged),
                               (_ValidateHandler, cmd.validateInputs),
                               (_PreviewHandler, cmd.executePreview),
                               (_ExecuteHandler, cmd.execute),
                               (_DestroyHandler, cmd.destroy)):
                h = cls()
                event.add(h)
                _handlers.append(h)
        except Exception:
            _ui().messageBox("Belt on Path failed to start:\n%s" % traceback.format_exc())


class _InputChangedHandler(adsk.core.InputChangedEventHandler):
    def notify(self, args):
        try:
            if _state.get("adding"):
                return
            changed = args.input
            if changed.id == "path":
                _expand_chain()
            elif changed.id == "profile":
                prof = _profile_by_index(_selected_index(_inp("profile")))
                _fill_widths(_inp("width"), prof, prof.widths[0])
                _inp("thickness").value = prof.thickness * fg.CM_PER_MM
            if changed.id in ("width", "profile"):
                item = _inp("width").selectedItem
                _inp("custom_width").isVisible = item is not None and item.name == CUSTOM
            _update_info()
        except Exception:
            _ui().messageBox("Belt on Path error:\n%s" % traceback.format_exc())


class _ValidateHandler(adsk.core.ValidateInputsEventHandler):
    def notify(self, args):
        try:
            ok = _inp("path").selectionCount > 0
            item = _inp("width").selectedItem
            if item is not None and item.name == CUSTOM:
                ok = ok and _inp("custom_width").value > 0
            ok = ok and _inp("thickness").value > 0
            args.areInputsValid = ok
        except Exception:
            args.areInputsValid = False


class _PreviewHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            if not _state.get("initialized"):
                # First preview: pick up curves that were pre-selected before the
                # command started (no inputChanged event is fired for those).
                _state["initialized"] = True
                _state["prev_sel"] = _selection_entities()
                _update_info()
            settings = _read_settings()
            if settings["preview"] and _state.get("valid"):
                _build(settings)
        except Exception:
            pass  # errors are reported in the info box / on OK


class _ExecuteHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            settings = _read_settings()
            _last.update(settings)
            _build(settings)
        except (PathError, beltcore.BeltError) as e:
            args.executeFailed = True
            args.executeFailedMessage = str(e)
        except Exception:
            args.executeFailed = True
            args.executeFailedMessage = "Belt on Path failed:\n%s" % traceback.format_exc()


class _DestroyHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        # Keep only the command-created handler alive between invocations.
        keep = [h for h in _handlers if isinstance(h, _CommandCreatedHandler)]
        del _handlers[:]
        _handlers.extend(keep)
        _state.clear()
