"""Hydraulic interface types and their mate rules.

Anchor convention (as in foundation and the sibling ``piping`` /
``pneumatics`` libraries): +Z is the outward normal of the face an
interface sits on, or the axis a part moves / screws along.

* ``HydraulicPort(port_type, size, thread, pressure_bar, name)`` (female):
  a threaded port on a block, cylinder, pump or fitting, origin on the
  spot face, +Z out of the port. ``port_type`` is ``ORB`` (SAE J1926-1 /
  ISO 11926-1), ``ISO6149`` (ISO 6149-1), ``BSPP`` (ISO 1179-1) or
  ``NPTF`` (ASME B1.20.3). ``pressure_bar`` is the port's rating.
  ``StudEnd(port_type, size, thread, pressure_bar)`` (male): the seating
  face of a fitting's stud end, +Z away from the thread. Rule: rigid; the
  port type and the thread must match (``connect`` refuses an ORB stud in
  an ISO 6149 port, or a 9/16-18 stud in a 3/4-16 port).
* ``FittingEnd(system, size, gender, pressure_bar)`` (neutral, like
  ``piping.PipeEnd``): a tube-fitting connection. ``system`` is ``24DEG``
  (ISO 8434-1, size ``L12``), ``ORFS`` (SAE J1453 / ISO 8434-3, size = dash)
  or ``JIC`` (SAE J514 37 degree, size = dash). ``male`` sits on a fitting
  body (the threaded cone / face / flare), ``female`` on a nut or a hose
  swivel. Origin on the sealing plane (cone mouth, seal face, flare
  nose), +Z out of the end. Rule: same system and size, opposite gender.
* ``TubeSocket(system, od)`` (female): where a tube enters a fitting (the
  cutting ring / sleeve bore), +Z out of the fitting; ``TubeEnd(od, wall,
  grade)`` (male): a tube end, +Z out of the tube. Rule: same OD; the tube
  end lands ``depth`` inside the socket (the tube stop).
* ``HoseEnd(hose, dash)`` (male) / ``HoseSocket(hose, dash)`` (female): a
  hose end in a crimp fitting's ferrule.
* ``SealElement(system, size)`` (male) / ``SealSeat(system, size)``
  (female): a cutting ring / braze sleeve / flare sleeve on its body end.
* ``ValveFace(standard, size)`` (male) / ``ValveSeat(standard, size)``
  (female): ISO 4401 valve-to-subplate interface. Rule: same size.
* ``PumpFlange(sae)`` / ``PumpMount(sae)``: SAE J744 two-bolt pump flange
  and its bell-housing seat; ``MotorFlange(iec)`` / ``MotorMount(iec)``:
  IEC 60072-1 B5 flange and its seat. Rule: same code.
* ``CylinderMount(style, bore)`` (male, on the cylinder: ME5 flange face,
  MS2 lug feet) / ``MountingSeat(style, bore)`` (female, on the machine).
* ``PistonRodEnd(thread)`` / ``RodEndSocket(thread)``: rod KK thread.
* ``FootPlate(style)`` / ``FootSeat(style)``: a part standing on a
  reservoir lid (bell-housing foot, manifold base, filter flange,
  strainer); ``ShaftEnd(d)`` / ``HubSeat(d)``: a coupling hub on a shaft.

Clevis / eye pins use foundation's ``PivotPin`` / ``PivotHole``; the piston
rod rides foundation's ``SlideRail`` / ``SlideCarriage``.

:func:`port_mismatch` and :func:`end_mismatch` give the same verdict as
the rules without an assembly.
"""

from __future__ import annotations

from typing import List

from cadbuildr.foundation.interfaces import Interface, Mate, mate_rule, same_value

from .errors import PortMismatch

__all__ = [
    "CylinderMount",
    "FittingEnd",
    "FootPlate",
    "FootSeat",
    "HubSeat",
    "HoseEnd",
    "HoseSocket",
    "HydraulicPort",
    "MotorFlange",
    "MotorMount",
    "MountingSeat",
    "PistonRodEnd",
    "PumpFlange",
    "PumpMount",
    "RodEndSocket",
    "SealElement",
    "SealSeat",
    "ShaftEnd",
    "StudEnd",
    "TubeEnd",
    "TubeSocket",
    "ValveFace",
    "ValveSeat",
    "check_port",
    "end_mismatch",
    "port_mismatch",
]


class HydraulicPort(Interface):
    """A threaded hydraulic port (+Z out of the port, origin on the spot
    face)."""

    PARAMS = ("port_type", "size", "thread", "pressure_bar", "name")
    ROLE = "female"
    AXISYMMETRIC = True


class StudEnd(Interface):
    """Seating face of a fitting stud end (+Z away from the thread)."""

    PARAMS = ("port_type", "size", "thread", "pressure_bar")
    ROLE = "male"
    AXISYMMETRIC = True


class FittingEnd(Interface):
    """A tube-fitting connection (+Z out of the end); see module doc."""

    PARAMS = ("system", "size", "gender", "pressure_bar")
    ROLE = "neutral"
    AXISYMMETRIC = True


class TubeSocket(Interface):
    """Tube entry of a fitting (+Z out of the fitting); ``depth`` = tube
    insertion depth from the socket origin to the tube stop."""

    PARAMS = ("system", "od", "depth")
    ROLE = "female"
    AXISYMMETRIC = True


class TubeEnd(Interface):
    """End of a hydraulic tube (+Z out of the tube)."""

    PARAMS = ("od", "wall", "grade")
    ROLE = "male"
    AXISYMMETRIC = True


class HoseEnd(Interface):
    """End of a hose (+Z out of the hose)."""

    PARAMS = ("hose", "dash")
    ROLE = "male"
    AXISYMMETRIC = True


class HoseSocket(Interface):
    """Ferrule of a crimp hose fitting (+Z out of the ferrule mouth);
    ``depth`` = hose insertion depth."""

    PARAMS = ("hose", "dash", "depth")
    ROLE = "female"
    AXISYMMETRIC = True


class SealSeat(Interface):
    """Where a fitting's sealing element seats on a body end (cone mouth /
    seal face / flare nose), +Z out of the end."""

    PARAMS = ("system", "size")
    ROLE = "female"
    AXISYMMETRIC = True


class SealElement(Interface):
    """A cutting ring, braze sleeve or flare sleeve on its seat (+Z toward
    the body)."""

    PARAMS = ("system", "size")
    ROLE = "male"
    AXISYMMETRIC = True


class ValveFace(Interface):
    """ISO 4401 valve mounting face (+Z out of the valve bottom); origin
    on the pattern origin (bolt F1)."""

    PARAMS = ("standard", "size")
    ROLE = "male"


class ValveSeat(Interface):
    """ISO 4401 mounting surface on a subplate / manifold (+Z up out of the
    seat); origin on the pattern origin (bolt F1)."""

    PARAMS = ("standard", "size")
    ROLE = "female"


class PumpFlange(Interface):
    """SAE J744 two-bolt pump flange face (+Z along the shaft, out of the
    pump); origin on the shaft axis."""

    PARAMS = ("sae",)
    ROLE = "male"
    CLOCK_SYMMETRY = 2


class PumpMount(Interface):
    """Seat for an SAE J744 pump flange (+Z toward the pump)."""

    PARAMS = ("sae",)
    ROLE = "female"
    CLOCK_SYMMETRY = 2


class MotorFlange(Interface):
    """IEC 60072-1 B5 flange face of a motor (+Z along the shaft)."""

    PARAMS = ("iec",)
    ROLE = "male"
    CLOCK_SYMMETRY = 4


class MotorMount(Interface):
    """Seat for an IEC B5 flange (+Z toward the motor)."""

    PARAMS = ("iec",)
    ROLE = "female"
    CLOCK_SYMMETRY = 4


class CylinderMount(Interface):
    """A cylinder's mounting face (ME5 flange front face / MS2 lug feet),
    +Z out of the face toward the machine."""

    PARAMS = ("style", "bore")
    ROLE = "male"
    CLOCK_SYMMETRY = 2


class MountingSeat(Interface):
    """Machine-side seat for a cylinder mounting (+Z toward the cylinder)."""

    PARAMS = ("style", "bore")
    ROLE = "female"
    CLOCK_SYMMETRY = 2


class FootPlate(Interface):
    """Underside of a part that stands on a plate (bell-housing foot,
    manifold base, filter flange, strainer top), +Z out of the face."""

    PARAMS = ("style",)
    ROLE = "male"
    CLOCK_SYMMETRY = 2


class FootSeat(Interface):
    """A seat for a ``FootPlate`` on a reservoir lid or base (+Z out of the
    seat face)."""

    PARAMS = ("style",)
    ROLE = "female"
    CLOCK_SYMMETRY = 2


class ShaftEnd(Interface):
    """End face of a drive shaft (+Z out along the shaft)."""

    PARAMS = ("d",)
    ROLE = "male"
    AXISYMMETRIC = True


class HubSeat(Interface):
    """Bore face of a coupling hub (+Z out of the hub, toward the shaft)."""

    PARAMS = ("d",)
    ROLE = "female"
    AXISYMMETRIC = True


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


# --------------------------------------------------------------------------- #
# Verdicts
# --------------------------------------------------------------------------- #


def port_mismatch(stud: StudEnd, port: HydraulicPort) -> List[str]:
    """Why a stud end does not go into a port ([] when it does)."""
    s, p = stud.params, port.params
    why: List[str] = []
    if s.get("port_type") != p.get("port_type"):
        why.append(
            f"{s.get('port_type')} stud end in a {p.get('port_type')} port: "
            "different port standards (sealing and thread differ)"
        )
    if str(s.get("thread")) != str(p.get("thread")):
        why.append(f"thread {s.get('thread')} != port thread {p.get('thread')}")
    return why


def check_port(stud: StudEnd, port: HydraulicPort) -> None:
    """Raise :class:`~.errors.PortMismatch` when the stud does not fit."""
    why = port_mismatch(stud, port)
    if why:
        raise PortMismatch("; ".join(why))


def end_mismatch(a: FittingEnd, b: FittingEnd) -> List[str]:
    """Why two fitting ends cannot be joined ([] when they can)."""
    pa, pb = a.params, b.params
    why: List[str] = []
    if pa.get("system") != pb.get("system"):
        why.append(
            f"{pa.get('system')} end on a {pb.get('system')} end: "
            "different tube-fitting systems (24DEG / ORFS / JIC do not mix)"
        )
    if str(pa.get("size")) != str(pb.get("size")):
        why.append(f"size {pa.get('size')} != {pb.get('size')}")
    if pa.get("gender") == pb.get("gender"):
        why.append(f"both ends are {pa.get('gender')}")
    return why


@mate_rule(StudEnd, HydraulicPort)
def stud_in_port(stud, port, ctx):
    """A fitting stud end screwed into a port: same standard and thread;
    the stud's seating face lands on the spot face."""
    for reason in port_mismatch(stud, port):
        ctx.require(False, f"{reason} (PortMismatch)")
    return Mate()


@mate_rule(FittingEnd, FittingEnd)
def fitting_ends(a, b, ctx, roll: float = 0.0):
    """Two tube-fitting ends made up on a common axis (nut on body, hose
    swivel on adapter)."""
    import math

    for reason in end_mismatch(a, b):
        ctx.require(False, f"{reason} (PortMismatch)")
    return Mate(rotate=math.radians(float(roll)))


@mate_rule(TubeEnd, TubeSocket)
def tube_in_socket(tube, socket, ctx):
    """A tube end pushed into a fitting up to the tube stop."""
    ok = same_value(tube.od, socket.od, tol=0.01)
    ctx.require(
        ok,
        f"tube OD {tube.od} mm does not fit a {socket.od} mm {socket.system} fitting "
        "(TubeSizeMismatch): use the fitting size of the tube",
    )
    if not ok:
        return None
    return Mate(at=(0.0, 0.0, -float(socket.depth or 0.0)))


@mate_rule(HoseEnd, HoseSocket)
def hose_in_ferrule(hose, socket, ctx):
    """A hose end crimped in a fitting ferrule."""
    ok = hose.hose == socket.hose and str(hose.dash) == str(socket.dash)
    ctx.require(
        ok,
        f"{hose.hose} -{hose.dash} hose in a {socket.hose} -{socket.dash} ferrule "
        "(PortMismatch): crimp fittings are made for one hose type and size",
    )
    if not ok:
        return None
    return Mate(at=(0.0, 0.0, -float(socket.depth or 0.0)))


mate_rule(SealElement, SealSeat, equal=["system", "size"])(None)
mate_rule(ValveFace, ValveSeat, equal=["standard", "size"])(None)
mate_rule(PumpFlange, PumpMount, equal=["sae"])(None)
mate_rule(MotorFlange, MotorMount, equal=["iec"])(None)
mate_rule(CylinderMount, MountingSeat, equal=["style", "bore"])(None)
mate_rule(FootPlate, FootSeat, equal=["style"])(None)
mate_rule(ShaftEnd, HubSeat, equal=["d"])(None)
mate_rule(PistonRodEnd, RodEndSocket, equal=["thread"])(None)
