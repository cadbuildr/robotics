"""Pneumatic interface types and their mate rules.

Anchor convention (as in foundation): +Z is the outward normal of the face
an interface sits on, or the axis a part moves / screws along.

* ``PortThread(thread)`` (female): a threaded port (cylinder EE, valve
  1..5, sub-base, FRL IN / OUT); +Z out of the port face.
  ``FittingThread(thread)`` (male): the seating face of a fitting, silencer
  or flow control; +Z away from the thread. Rule: rigid; the thread pair
  must screw together (:func:`~.threads.check_thread_pair`: same size and
  form; R taper into a G port warns).
* ``TubePort(od)`` (female): a push-in collet face; +Z out of the fitting.
  ``TubeEnd(od, material)`` (male): a tube end; +Z out of the tube. Rule:
  rigid at the insertion depth; the tube OD must equal the port OD.
* ``CylinderMount(standard, size)`` (female, 4-fold symmetric): an end-cap
  mounting face with the TG thread pattern; ``MountingFace(standard,
  size)`` (male): the cylinder-side face of a foot, flange, swivel or
  trunnion flange. Rule: rigid, same standard and size.
* ``PistonRodEnd(thread)`` (male): the rod end shoulder (+Z out along the
  rod); ``RodEndSocket(thread)`` (female): the thread face of a rod clevis,
  rod eye or coupling. Rule: rigid, same thread.
* ``ValveFace(standard, size)`` / ``ValveSeat(standard, size)``: ISO 5599-1
  valve-to-sub-base interface. Rule: rigid, same standard and size.
* ``ModuleOut(series)`` / ``ModuleIn(series)``: modular FRL side faces.
  Rule: rigid, same series.
* ``TrunnionPin(d)`` / ``TrunnionBearing(d)``: trunnion pins in their
  supports. Rule: revolute, same d.

Clevis and rod-eye pins use foundation's ``PivotPin`` / ``PivotHole``
(revolute).
"""

from __future__ import annotations

from cadbuildr.foundation.interfaces import Interface, Mate, mate_rule, same_value

from .errors import ThreadMismatch
from .threads import check_thread_pair

__all__ = [
    "CylinderMount",
    "FittingThread",
    "ModuleIn",
    "ModuleOut",
    "MountingFace",
    "PistonRodEnd",
    "PortThread",
    "RodEndSocket",
    "TrunnionBearing",
    "TrunnionPin",
    "TubeEnd",
    "TubePort",
    "ValveFace",
    "ValveSeat",
]


class PortThread(Interface):
    """A threaded pneumatic port (+Z out of the port face)."""

    PARAMS = ("thread", "name")
    ROLE = "female"
    AXISYMMETRIC = True


class FittingThread(Interface):
    """Seating face of a threaded fitting (+Z away from the thread)."""

    PARAMS = ("thread",)
    ROLE = "male"
    AXISYMMETRIC = True


class TubePort(Interface):
    """Push-in tube port of a fitting (+Z out of the collet face)."""

    PARAMS = ("od", "depth")
    ROLE = "female"
    AXISYMMETRIC = True


class TubeEnd(Interface):
    """End of a pneumatic tube (+Z out of the end)."""

    PARAMS = ("od", "material")
    ROLE = "male"
    AXISYMMETRIC = True


class CylinderMount(Interface):
    """Cylinder end-cap mounting face (+Z outward): the standard's thread
    pattern (ISO 15552 TG square, ISO 21287, ISO 6432 nose)."""

    PARAMS = ("standard", "size")
    ROLE = "female"
    CLOCK_SYMMETRY = 4


class MountingFace(Interface):
    """Cylinder-side face of a mounting (+Z toward the cylinder)."""

    PARAMS = ("standard", "size")
    ROLE = "male"
    CLOCK_SYMMETRY = 4


class PistonRodEnd(Interface):
    """Piston rod end shoulder (+Z out along the rod)."""

    PARAMS = ("thread",)
    ROLE = "male"
    AXISYMMETRIC = True


class RodEndSocket(Interface):
    """Thread face of a rod-end attachment (+Z toward the rod)."""

    PARAMS = ("thread",)
    ROLE = "female"
    AXISYMMETRIC = True


class ValveFace(Interface):
    """Valve mounting face (+Z out of the valve's bottom)."""

    PARAMS = ("standard", "size")
    ROLE = "male"


class ValveSeat(Interface):
    """Sub-base / manifold station face (+Z up out of the seat)."""

    PARAMS = ("standard", "size")
    ROLE = "female"


class ModuleOut(Interface):
    """Outlet side face of a modular FRL unit (+Z downstream)."""

    PARAMS = ("series",)
    ROLE = "male"


class ModuleIn(Interface):
    """Inlet side face of a modular FRL unit (+Z upstream)."""

    PARAMS = ("series",)
    ROLE = "female"


class TrunnionPin(Interface):
    """A trunnion pin axis (+Z along the pin, origin at its shoulder)."""

    PARAMS = ("d",)
    ROLE = "male"
    AXISYMMETRIC = True


class TrunnionBearing(Interface):
    """A trunnion support bore (+Z out of the inner bearing face)."""

    PARAMS = ("d",)
    ROLE = "female"
    AXISYMMETRIC = True


@mate_rule(FittingThread, PortThread)
def fitting_in_port(fitting, port, ctx):
    """A threaded fitting screws into a port: same size and thread form."""
    try:
        note = check_thread_pair(fitting.thread, port.thread)
    except ThreadMismatch as exc:
        ctx.require(False, str(exc))
        return None
    except ValueError as exc:  # unknown designation
        ctx.require(False, str(exc))
        return None
    if note:
        ctx.warn("thread_form", note, fix="use a fitting with the port's thread form")
    return Mate()


@mate_rule(TubeEnd, TubePort)
def tube_in_port(tube, port, ctx):
    """A tube pushes into a push-in port of the same OD (seated at the
    insertion depth)."""
    ok = same_value(tube.od, port.od)
    ctx.require(
        ok,
        f"tube OD {tube.od} mm does not fit a {port.od} mm push-in port "
        f"(TubeSizeMismatch): use a {port.od} mm tube or a reducer fitting",
    )
    if not ok:
        return None
    depth = float(port.depth or 0.0)
    # The tube end sits ``depth`` inside the port: move the mate along the
    # port's -Z.
    return Mate(at=(0.0, 0.0, -depth))


mate_rule(CylinderMount, MountingFace, equal=["standard", "size"])(None)
mate_rule(PistonRodEnd, RodEndSocket, equal=["thread"])(None)
mate_rule(ValveFace, ValveSeat, equal=["standard", "size"])(None)
mate_rule(ModuleOut, ModuleIn, equal=["series"])(None)
mate_rule(TrunnionPin, TrunnionBearing, joint="revolute", equal=["d"])(None)
