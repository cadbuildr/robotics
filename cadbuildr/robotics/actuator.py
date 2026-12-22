"""Vendor-neutral rotary actuator interface: swap a Dynamixel for an RMD-X.

Every actuator, hobby servo or vendor joint module, carries two anchors with
the same names, so code written against one fits any other:

``actuator_output``
    On the output flange face, on the rotation axis, +Z out of the actuator
    (the rotation axis). Interface :class:`ActuatorOutput` (bolt pattern).
``actuator_mount``
    On the housing face the actuator is bolted by, +Z out of that face.
    Interface :class:`ActuatorMount` (bolt pattern).

Mates:

* ``ActuatorOutput(pattern)`` <-> ``OutputSeat(pattern)``: **revolute** about
  the output axis; the joint ``angle`` is the actuator position.
* ``ActuatorMount(pattern)`` <-> ``MountSeat(pattern)``: rigid.

``pattern`` is a :class:`~cadbuildr.stdlib.standards.BoltCircle` key (the
bolt-circle type lives in stdlib, shared with flanges and hubs; it is
re-exported here) (``"6xM3@PCD26"``); ``None`` on
either side matches anything (a seat that takes any actuator, or an actuator
whose pattern is not published). A pattern of ``n`` holes clocks in 360/n
degree steps.

Each actuator class also exposes :attr:`ACTUATOR` (:class:`ActuatorSpec`):
the axis, both bolt circles and the face positions, so a bracket can be sized
before the part is built (:func:`actuator_spec`). :class:`FlangePlate` is a
round adapter plate drilled for any two bolt circles.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional, Tuple

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import Interface, mate_rule

from cadbuildr.robotics._library import part
from cadbuildr.stdlib.standards.bolt_circle import BoltCircle

from ._geom import cylinder_z, hole_z

__all__ = [
    "ActuatorMount",
    "ActuatorOutput",
    "ActuatorSpec",
    "BoltCircle",
    "FlangePlate",
    "MountSeat",
    "OutputSeat",
    "actuator_spec",
    "add_actuator_anchors",
    "is_actuator",
]


@dataclass(frozen=True)
class ActuatorSpec:
    """Where an actuator's output and mount faces sit, in its part frame.

    The rotation axis is ``axis`` through the origin; ``output_z`` and
    ``mount_z`` are positions along it. ``mount_normal`` is +1 when the mount
    face looks along +axis (a front flange beside the output), -1 when it looks
    back (a rear face).
    """

    output: Optional[BoltCircle]
    mount: Optional[BoltCircle]
    output_z: float
    mount_z: float
    mount_normal: int = 1
    axis: Tuple[float, float, float] = (0.0, 0.0, 1.0)

    def to_json(self) -> dict:
        return {
            "axis": list(self.axis),
            "output": self.output.to_json() if self.output else None,
            "mount": self.mount.to_json() if self.mount else None,
            "output_z": self.output_z,
            "mount_z": self.mount_z,
            "mount_normal": self.mount_normal,
        }


class ActuatorOutput(Interface):
    """Output flange face of a rotary actuator (+Z out along the axis)."""

    PARAMS = ("pattern", "model")
    ROLE = "male"
    AXISYMMETRIC = True


class OutputSeat(Interface):
    """Face of a link or horn bolted to an actuator output (+Z toward it)."""

    PARAMS = ("pattern",)
    ROLE = "female"
    AXISYMMETRIC = True


class ActuatorMount(Interface):
    """Housing face an actuator is bolted by (+Z out of the face)."""

    PARAMS = ("pattern", "model")
    ROLE = "male"


class MountSeat(Interface):
    """Bracket face an actuator housing bolts to (+Z toward the actuator)."""

    PARAMS = ("pattern",)
    ROLE = "female"


@mate_rule(ActuatorOutput, OutputSeat, joint="revolute", equal=["pattern"])
def link_on_actuator_output(output, seat, ctx):
    """A link bolted to an actuator output flange: turns with the actuator."""
    return None


@mate_rule(ActuatorMount, MountSeat, equal=["pattern"])
def actuator_on_mount(mount, seat, ctx):
    """An actuator housing bolted to a bracket with the same bolt circle."""
    return None


def add_actuator_anchors(component: Any, spec: ActuatorSpec, model: str) -> None:
    """Add ``actuator_output`` and ``actuator_mount`` (with their interfaces)
    to ``component`` from ``spec``. The axis must be +Z."""
    if tuple(spec.axis) != (0.0, 0.0, 1.0):
        raise ValueError("add_actuator_anchors: the actuator axis must be +Z")
    out = component.add_anchor(
        make_anchor("actuator_output", (0.0, 0.0, spec.output_z))
    )
    o = spec.output
    component.add_interface(
        ActuatorOutput(
            pattern=o.key if o else None,
            model=model,
            clock_symmetry=o.count if o else None,
        ),
        out,
    )
    mount = component.add_anchor(
        make_anchor(
            "actuator_mount", (0.0, 0.0, spec.mount_z), z_down=spec.mount_normal < 0
        )
    )
    m = spec.mount
    component.add_interface(
        ActuatorMount(
            pattern=m.key if m else None,
            model=model,
            clock_symmetry=m.count if m else None,
        ),
        mount,
    )


def actuator_spec(obj: Any) -> ActuatorSpec:
    """The :class:`ActuatorSpec` of an actuator class or instance."""
    spec = getattr(obj, "ACTUATOR", None)
    if isinstance(spec, ActuatorSpec):
        return spec
    raise TypeError(f"{obj!r} is not an actuator (no ACTUATOR spec)")


def is_actuator(obj: Any) -> bool:
    return isinstance(getattr(obj, "ACTUATOR", None), ActuatorSpec)


@part(
    category="Actuators",
    name="Actuator flange plate",
    description="Round adapter plate drilled for an actuator bolt circle on one side and a link bolt circle on the other.",
)
class FlangePlate(Part):
    """Round plate drilled with clearance holes for two bolt circles.

    Seat it on an actuator output (``seat="output"``: anchor ``seat`` carries
    :class:`OutputSeat`) or on a bracket for the housing (``seat="mount"``:
    :class:`MountSeat`). The plate lies on z = 0 .. ``thickness``; the seat
    face is z = 0 looking -Z.

    Args:
        pcd, count, thread: the actuator bolt circle.
        diameter: plate diameter (0: ``pcd`` + 4 x clearance).
        thickness: plate thickness.
        bore: centre bore diameter (0: none).
        seat: ``output`` or ``mount``.
    """

    def __init__(
        self,
        pcd: float = 26.0,
        count: int = 6,
        thread: str = "M3",
        diameter: float = 0.0,
        thickness: float = 4.0,
        bore: float = 0.0,
        seat: str = "output",
    ):
        if seat not in ("output", "mount"):
            raise ValueError("FlangePlate: seat is 'output' or 'mount'")
        circle = BoltCircle(pcd, int(count), thread)
        d = diameter or pcd + 4.0 * circle.clearance_d
        cylinder_z(self, 0.0, 0.0, d, 0.0, thickness)
        for x, y in circle.points():
            hole_z(self, x, y, circle.clearance_d, 0.0, thickness)
        if bore:
            hole_z(self, 0.0, 0.0, bore, 0.0, thickness)
        self.circle = circle
        self.paint("#9aa0a6")
        anchor = self.add_anchor(make_anchor("seat", (0.0, 0.0, 0.0), z_down=True))
        iface = OutputSeat if seat == "output" else MountSeat
        self.add_interface(
            iface(pattern=circle.key, clock_symmetry=circle.count), anchor
        )
        self.add_anchor(make_anchor("top", (0.0, 0.0, thickness)))
