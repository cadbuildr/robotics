"""Servos modelled in the servo frame, with an envelope joint builders can read.

Servo frame (millimetres): the output axis is +Z through the origin, the case
runs toward −X (``x_long`` < 0) and ends ``x_short`` past the axis on +X, the
case is ``2 * half_width`` wide on Y and spans ``back_face`` .. ``output_face``
on Z (the output face is where a horn sits). A rear idler boss, when the servo
has one, sticks out ``idler_h`` below the back face on the axis.

Joint builders (``cadbuildr-motion``'s ``ServoJoint`` / ``CompactJoint``) read
``ENVELOPE`` to size cradles, brackets and bearings, ``VARIANTS`` /
``DEFAULT_VARIANT`` for the bill of materials, and build the part with
``cls(variant)``. The robotics catalogue servos (:class:`BusServo`,
:class:`HobbyServo`) keep their own case frame for brackets and plates.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import ClassVar, Dict, Optional

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.library import OneOf

from cadbuildr.robotics._library import part

from ._geom import cylinder_z, hole_z, polygon_z, rounded_box, spline_points
from .actuator import ActuatorSpec, BoltCircle, add_actuator_anchors
from .interfaces import ServoOutput
from .servos import SPLINES

__all__ = [
    "DynamixelX330",
    "STS3215",
    "STS3215_VARIANTS",
    "ServoEnvelope",
    "ServoVariant",
    "XL330_VARIANTS",
]


@dataclass(frozen=True)
class ServoEnvelope:
    """Case extents and output geometry in the servo frame (mm)."""

    x_short: float  # case end on +X, past the output axis
    x_long: float  # case end on −X (negative)
    half_width: float  # case half width on Y
    body_half_height: float  # case half height on Z (case centred on z = 0)
    output_face: float  # z of the face the horn seats on
    back_face: float  # z of the case back (negative)
    spline_d: float = 0.0  # output spline major diameter (0: flat horn flange)
    spline_h: float = 0.0  # spline height above the output face
    idler_d: float = 0.0  # rear idler boss diameter (0: none)
    idler_h: float = 0.0  # rear idler boss height below the back face


@dataclass(frozen=True)
class ServoVariant:
    """One orderable version of a servo."""

    part_number: str
    mass_g: float
    price_usd: float
    datasheet: str


# Orderable versions. Estimated: prices (list prices, Dec 2026).
STS3215_VARIANTS = {
    "C001": ServoVariant(
        "Feetech STS3215-C001 (7.4 V, 1:345)", 55.0, 16.0, "https://www.feetechrc.com/"
    ),
    "C044": ServoVariant(
        "Feetech STS3215-C044 (7.4 V, 1:191)", 55.0, 16.0, "https://www.feetechrc.com/"
    ),
    "C046": ServoVariant(
        "Feetech STS3215-C046 (7.4 V, 1:147)", 55.0, 16.0, "https://www.feetechrc.com/"
    ),
}

XL330_VARIANTS = {
    "M288": ServoVariant(
        "ROBOTIS XL330-M288-T",
        18.0,
        23.9,
        "https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/",
    ),
    "M077": ServoVariant(
        "ROBOTIS XL330-M077-T",
        18.0,
        23.9,
        "https://emanual.robotis.com/docs/en/dxl/x/xl330-m077/",
    ),
}


class _FrameServo(Part):
    ACTUATOR: ClassVar[ActuatorSpec]
    ENVELOPE: ClassVar[ServoEnvelope]
    VARIANTS: ClassVar[Dict[str, ServoVariant]]
    DEFAULT_VARIANT: ClassVar[str]
    COLOR: ClassVar[str] = "#141416"

    def _build(self, variant: Optional[str]) -> None:
        variant = variant or self.DEFAULT_VARIANT
        if variant not in self.VARIANTS:
            raise KeyError(
                f"Unknown {type(self).__name__} variant {variant!r}; known: {sorted(self.VARIANTS)}"
            )
        e = self.ENVELOPE
        self.variant = variant
        self.spec = self.VARIANTS[variant]
        length = e.x_short - e.x_long
        cx = (e.x_short + e.x_long) / 2.0
        top = e.body_half_height
        rounded_box(self, cx, 0.0, length, 2 * e.half_width, 1.5, e.back_face, top)
        if e.output_face > top:  # output boss up to the horn seat
            cylinder_z(self, 0.0, 0.0, self.BOSS_D, top - 0.01, e.output_face)
        if e.spline_h > 0:
            spline = SPLINES["25T"]
            polygon_z(
                self,
                spline_points(
                    0.0, 0.0, int(spline["teeth"]), e.spline_d, spline["root_d"]
                ),
                e.output_face - 0.01,
                e.output_face + e.spline_h,
            )
            hole_z(
                self,
                0.0,
                0.0,
                spline["screw_d"],
                e.output_face + e.spline_h - spline["screw_depth"],
                e.output_face + e.spline_h,
            )
        else:  # flat horn flange with four tapped holes
            for x, y in ((4.0, 4.0), (-4.0, 4.0), (-4.0, -4.0), (4.0, -4.0)):
                hole_z(self, x, y, 1.6, e.output_face - 3.0, e.output_face)
        if e.idler_d:
            cylinder_z(
                self, 0.0, 0.0, e.idler_d, e.back_face - e.idler_h, e.back_face + 0.01
            )
        self.paint(self.COLOR)
        out = self.add_anchor(make_anchor("output", (0.0, 0.0, e.output_face)))
        self.add_interface(
            ServoOutput(spline=self.SPLINE, model=type(self).__name__), out
        )
        self.add_anchor(make_anchor("back", (0.0, 0.0, e.back_face), z_down=True))
        # The vendor-neutral actuator anchors (robotics.actuator).
        add_actuator_anchors(self, self.ACTUATOR, type(self).__name__)


@part(
    category="Servos",
    name="STS3215 (servo frame)",
    description="Feetech STS3215 serial-bus servo in the servo frame (output axis +Z, case toward -X), with its envelope for joint builders.",
)
class STS3215(_FrameServo):
    """Feetech STS3215 serial-bus servo, 25T output, rear idler boss.

    Source: Feetech STS3215 drawing (case 45.2 x 24.7 mm, output 11.6 mm from
    the case centre) and the :data:`BUS_SERVOS` row of :class:`BusServo`.
    Estimated: case height without the boss (32), boss height (1.5), the rear
    idler boss (Ø6 x 4: a 676ZZ 6x10x3 bearing fits it), prices.

    Args:
        variant: gear ratio / voltage version (``VARIANTS``).
    """

    SPLINE: ClassVar[str] = "25T"
    BOSS_D: ClassVar[float] = 20.0
    ENVELOPE: ClassVar[ServoEnvelope] = ServoEnvelope(
        x_short=45.2 / 2 - 11.6,
        x_long=-(45.2 / 2 + 11.6),
        half_width=24.7 / 2,
        body_half_height=16.0,
        output_face=17.5,
        back_face=-16.0,
        spline_d=5.92,
        spline_h=3.6,
        idler_d=6.0,
        idler_h=4.0,
    )
    VARIANTS: ClassVar[Dict[str, ServoVariant]] = STS3215_VARIANTS
    # Actuator interface: the horn screw on the axis; no published case
    # bolt pattern (the mount pattern matches any seat).
    ACTUATOR: ClassVar[ActuatorSpec] = ActuatorSpec(
        output=BoltCircle(0.0, 1, "M3"),
        mount=None,
        output_z=17.5,
        mount_z=-16.0,
        mount_normal=-1,
    )
    DEFAULT_VARIANT: ClassVar[str] = "C001"

    def __init__(self, variant: OneOf[STS3215_VARIANTS] = "C001"):
        self._build(variant)


@part(
    category="Servos",
    name="Dynamixel XL330 (servo frame)",
    description="ROBOTIS Dynamixel XL330 smart servo in the servo frame (output axis +Z, case toward -X), with its envelope for joint builders.",
)
class DynamixelX330(_FrameServo):
    """ROBOTIS Dynamixel XL330 (M288 / M077): 20 x 34 x 26 mm case, flat
    horn flange, no rear boss (a joint builder screws a printed idler hub to
    the back face instead).

    Source: ROBOTIS e-Manual XL330-M288-T / XL330-M077-T (case, mass, price).
    Estimated: the output axis 10 mm from the +X end, horn-hole pattern.

    Args:
        variant: gear ratio (``VARIANTS``).
    """

    SPLINE: ClassVar[str] = "flange"
    BOSS_D: ClassVar[float] = 0.0
    ENVELOPE: ClassVar[ServoEnvelope] = ServoEnvelope(
        x_short=10.0,
        x_long=-24.0,
        half_width=10.0,
        body_half_height=13.0,
        output_face=13.0,
        back_face=-13.0,
    )
    VARIANTS: ClassVar[Dict[str, ServoVariant]] = XL330_VARIANTS
    # Actuator interface: the four M2 horn holes (8 mm square = PCD 11.31).
    ACTUATOR: ClassVar[ActuatorSpec] = ActuatorSpec(
        output=BoltCircle(8.0 * 2**0.5, 4, "M2", depth=3.0, angle0=45.0),
        mount=None,
        output_z=13.0,
        mount_z=-13.0,
        mount_normal=-1,
    )
    DEFAULT_VARIANT: ClassVar[str] = "M288"

    def __init__(self, variant: OneOf[XL330_VARIANTS] = "M288"):
        self._build(variant)
