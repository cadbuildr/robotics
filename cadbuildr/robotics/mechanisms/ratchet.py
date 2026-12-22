"""Ratchet and pawl: a sawtooth wheel that turns freely one way (the pawl
rides up each tooth and drops off it) and locks the other way.

* ``RatchetWheel`` — sawtooth wheel on its axis, ``z = 0 .. thickness``,
  outline from :func:`~cadbuildr.robotics.mechanisms.kinematics.ratchet_outline_radius`.
* ``Pawl`` — lever from its pivot (origin) to a pointed tip at
  ``(length, 0)``.
* ``RatchetBase`` — plate with the wheel pivot at the origin and the pawl
  pivot above-right of the rim.
* ``RatchetPawl`` (assembly) — the wheel angle input turns the wheel; the
  pawl angle is solved so its tip rests on the teeth
  (:func:`~cadbuildr.robotics.mechanisms.kinematics.ratchet_pawl_angle`).
"""

from __future__ import annotations

import math
from typing import List, Tuple

from cadbuildr.foundation import (
    Assembly,
    Circle,
    Extrusion,
    Part,
    Point,
    Polygon,
    Sketch,
    StringParameter,
    make_anchor,
)
from cadbuildr.foundation.library import Num
from cadbuildr.robotics._library import assembly, part

from .interfaces import PivotBottom, PivotTop
from .kinematics import MechanismError, ratchet_pawl_angle
from .links import LINK_COLORS

__all__ = ["Pawl", "RatchetBase", "RatchetPawl", "RatchetWheel", "ratchet_wheel_points"]

WHEEL_COLOR = "#9ea4ab"
PAWL_COLOR = "#c2453d"


def ratchet_wheel_points(
    teeth: int, tip_radius: float, root_radius: float
) -> List[Tuple[float, float]]:
    """Counter-clockwise sawtooth outline: per tooth a radial face (root ->
    tip) on ``phi_k = 2 pi k / n``, then the slope back to the root."""
    n = int(teeth)
    pitch = 2 * math.pi / n
    pts: List[Tuple[float, float]] = []
    for k in range(n):
        a = k * pitch
        pts.append((root_radius * math.cos(a), root_radius * math.sin(a)))
        for j in range(6):
            aa = a + pitch * j / 6
            r = tip_radius - (tip_radius - root_radius) * j / 6
            pts.append((r * math.cos(aa), r * math.sin(aa)))
    return pts


def _pivots(part_: Part, t: float, d: float) -> None:
    bottom = part_.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
    top = part_.add_anchor(make_anchor("top", (0.0, 0.0, t)))
    part_.add_interface(PivotBottom(d=d), bottom)
    part_.add_interface(PivotTop(d=d), top)


@part(
    category="Intermittent/Ratchet",
    name="Ratchet wheel",
    description="Sawtooth ratchet wheel (radial locking faces, sloped backs): turns freely counter-clockwise under a pawl, locks clockwise.",
    configurations={
        "12 teeth": dict(teeth=12),
        "24 teeth fine": dict(teeth=24, tooth_depth=3),
    },
)
class RatchetWheel(Part):
    """Ratchet wheel.

    Args:
        teeth: tooth count.
        tip_radius: tooth tip radius.
        tooth_depth: radial tooth depth.
        thickness: wheel thickness.
        bore: axle bore diameter.
    """

    def __init__(
        self,
        teeth: Num(min=6, max=120, step=1, integer=True, unit=None) = 12,
        tip_radius: Num(min=8, max=300, step=0.5) = 30,
        tooth_depth: Num(min=0.5, max=30, step=0.5) = 5,
        thickness: Num(min=1, max=30, step=0.5) = 5,
        bore: Num(min=1, max=40, step=0.5) = 6,
    ):
        n, rt, h, t = (
            int(teeth),
            float(tip_radius),
            float(tooth_depth),
            float(thickness),
        )
        rr = rt - h
        if rr <= float(bore) / 2 + 2:
            raise MechanismError(
                "ratchet teeth reach the bore: shallower teeth or larger wheel"
            )
        self.add_operation(
            Extrusion(
                Polygon.from_points(Sketch(self.xy()), ratchet_wheel_points(n, rt, rr)),
                t,
            )
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(bore) / 2), t, cut=True
            )
        )
        self.teeth, self.tip_radius, self.root_radius, self.thickness = n, rt, rr, t
        _pivots(self, t, float(bore))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.paint(WHEEL_COLOR)


@part(
    category="Intermittent/Ratchet",
    name="Pawl",
    description="Pawl lever: pivot hole at the origin, pointed tip at (length, 0).",
)
class Pawl(Part):
    """Pawl.

    Args:
        length: pivot to tip distance.
        width: lever width at the pivot.
        thickness: lever thickness.
        pin: pivot pin diameter.
    """

    def __init__(
        self,
        length: Num(min=5, max=200, step=0.5) = 26,
        width: Num(min=3, max=40, step=0.5) = 9,
        thickness: Num(min=1, max=30, step=0.5) = 5,
        pin: Num(min=1, max=20, step=0.5) = 4,
    ):
        L, w, t = float(length), float(width), float(thickness)
        r = w / 2
        pts = [
            (r * math.cos(a), r * math.sin(a))
            for a in (math.pi / 2 + math.pi * i / 12 for i in range(13))
        ]
        pts += [(L * 0.6, -r * 0.8), (L, 0.0), (L * 0.6, r * 0.8)]
        self.add_operation(Extrusion(Polygon.from_points(Sketch(self.xy()), pts), t))
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(pin) / 2), t, cut=True
            )
        )
        self.length = L
        _pivots(self, t, float(pin))
        self.add_anchor(make_anchor("tip", (L, 0.0, 0.0)))
        self.paint(PAWL_COLOR)


@part(
    category="Intermittent/Ratchet",
    name="Ratchet base",
    description="Base plate with the ratchet wheel pivot at the origin and a pawl pivot outside the rim.",
)
class RatchetBase(Part):
    """Ratchet base.

    Args:
        pawl_x: pawl pivot x.
        pawl_y: pawl pivot y.
        size: plate half size around the wheel.
        height: plate thickness.
        wheel_pin: wheel pivot diameter.
        pawl_pin: pawl pivot diameter.
    """

    def __init__(
        self,
        pawl_x: Num(min=-300, max=300, step=0.5) = 12,
        pawl_y: Num(min=-300, max=300, step=0.5) = 40,
        size: Num(min=10, max=400, step=1) = 40,
        height: Num(min=1, max=30, step=0.5) = 5,
        wheel_pin: Num(min=1, max=40, step=0.5) = 6,
        pawl_pin: Num(min=1, max=20, step=0.5) = 4,
    ):
        px, py, s, h = float(pawl_x), float(pawl_y), float(size), float(height)
        x0, x1 = min(-s, px - 10), max(s, px + 10)
        y0, y1 = min(-s, py - 10), max(s, py + 10)
        self.add_operation(
            Extrusion(
                Polygon.from_points(
                    Sketch(self.xy()), [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                ),
                h,
            )
        )
        for x, y, dd in ((0.0, 0.0, wheel_pin), (px, py, pawl_pin)):
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), x, y), float(dd) / 2), h, cut=True
                )
            )
        wheel = self.add_anchor(make_anchor("wheel_top", (0.0, 0.0, h)))
        pawl = self.add_anchor(make_anchor("pawl_top", (px, py, h)))
        self.add_interface(PivotTop(d=float(wheel_pin)), wheel)
        self.add_interface(PivotTop(d=float(pawl_pin)), pawl)
        self.pawl_pivot = (px, py)
        self.paint(LINK_COLORS["ground"])


@assembly(
    category="Intermittent/Ratchet",
    name="Ratchet and pawl",
    description="Ratchet wheel and pawl on a base: the wheel angle input turns the wheel, the pawl is solved to rest on the teeth (riding up each slope, dropping off each face); free counter-clockwise, locked clockwise.",
    configurations={
        "12 teeth": dict(teeth=12),
        "20 teeth": dict(teeth=20, tooth_depth=3.5),
    },
)
class RatchetPawl(Assembly):
    """Ratchet and pawl. ``pawl_angle_deg`` (absolute), ``pawl_lift`` (tip
    radius above the tooth root); ``set_pose(deg)`` turns the wheel.

    Args:
        wheel_angle: wheel rotation, degrees.
        teeth: tooth count.
        tip_radius: tooth tip radius.
        tooth_depth: tooth depth.
        thickness: wheel / pawl thickness.
    """

    def __init__(
        self,
        wheel_angle: Num(min=-720, max=720, step=0.5, unit="deg") = 0,
        teeth: Num(min=6, max=120, step=1, integer=True, unit=None) = 12,
        tip_radius: Num(min=10, max=300, step=0.5) = 30,
        tooth_depth: Num(min=0.5, max=30, step=0.5) = 5,
        thickness: Num(min=1, max=30, step=0.5) = 5,
    ):
        rt, h, t = float(tip_radius), float(tooth_depth), float(thickness)
        # Pawl pivot above the rim, slightly right; the pawl points down-left
        # onto the teeth near the top of the wheel.
        px, py = 0.4 * rt, rt + 10.0
        length = math.hypot(px - 0.0, py - (rt - h * 0.5)) + 1.0
        wheel = RatchetWheel(teeth=teeth, tip_radius=rt, tooth_depth=h, thickness=t)
        pawl = Pawl(length=length, thickness=t)
        base = RatchetBase(pawl_x=px, pawl_y=py, size=rt + 8)
        for p, nm in ((base, "ratchet_base"), (wheel, "ratchet_wheel"), (pawl, "pawl")):
            p.name = StringParameter(value=nm)
        self.ground(base)
        self.wheel_joint = self.connect(
            wheel.interface("bottom"), base.interface("wheel_top")
        ).joint
        self.pawl_joint = self.connect(
            pawl.interface("bottom"), base.interface("pawl_top")
        ).joint
        self.wheel, self.pawl, self.base = wheel, pawl, base
        self._pivot, self._length = (px, py), length
        self.set_pose(float(wheel_angle))

    def _solve(self, theta: float) -> float:
        w = self.wheel
        px, py = self._pivot
        # outside: pointing straight left (well clear); inside: toward the axis
        toward = math.atan2(-py, -px)
        return ratchet_pawl_angle(
            theta,
            w.teeth,
            w.tip_radius,
            w.root_radius,
            (px, py),
            self._length,
            (math.pi, toward),
        )

    @property
    def pawl_angle_deg(self) -> float:
        return math.degrees(self.pawl_joint.angle.value)

    @property
    def pawl_lift(self) -> float:
        a = self.pawl_joint.angle.value
        tx = self._pivot[0] + self._length * math.cos(a)
        ty = self._pivot[1] + self._length * math.sin(a)
        return math.hypot(tx, ty) - self.wheel.root_radius

    def set_pose(self, wheel_angle_deg: float) -> None:
        """Turn the wheel (deg); the pawl drops onto the teeth."""
        theta = math.radians(float(wheel_angle_deg))
        self.wheel_joint.set_angle(theta)
        self.pawl_joint.set_angle(self._solve(theta))
        self.wheel_angle = float(wheel_angle_deg)
