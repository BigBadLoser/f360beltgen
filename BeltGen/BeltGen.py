"""BeltGen - timing belt generator add-in for Autodesk Fusion.

Adds "Belt on Path" to SOLID > CREATE.
"""

import traceback

import adsk.core

from .commands import belt_command


def run(context):
    try:
        belt_command.start()
    except Exception:
        adsk.core.Application.get().userInterface.messageBox(
            "BeltGen failed to start:\n%s" % traceback.format_exc())


def stop(context):
    try:
        belt_command.stop()
    except Exception:
        adsk.core.Application.get().userInterface.messageBox(
            "BeltGen failed to stop:\n%s" % traceback.format_exc())
