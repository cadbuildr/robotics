"""Compliant flexures: monolithic hinges and guides sized by stiffness.

* ``NotchHinge`` — bar with two circular notches (a thin neck) that bends
  like a pivot; ``stiffness`` (N·mm/rad, Paros-Weisbord) and
  ``max_angle_deg`` (rotation at the material's allowable stress).
* ``ParallelFlexure`` — base and stage joined by two parallel blades: a
  frictionless straight guide; ``stiffness`` (N/mm) and ``max_deflection``
  (mm, at the allowable stress).

Both lie in XY and are extruded ``depth`` along +Z. Materials: Young's
modulus and an allowable (fatigue-safe) stress per entry of :data:`MATERIALS`.
"""

from __future__ import annotations

import math
from typing import ClassVar, Dict

from cadbuildr.foundation import (
    Circle,
    Extrusion,
    Part,
    Point,
    Polygon,
    Sketch,
    make_anchor,
)
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from .kinematics import (
    MechanismError,
    notch_hinge_stiffness,
    parallel_flexure_stiffness,
)

__all__ = ["MATERIALS", "NotchHinge", "ParallelFlexure"]

#: E (MPa) and allowable stress (MPa, roughly 40-50 % of yield, fatigue-safe).
MATERIALS: Dict[str, Dict[str, float]] = {
    "Aluminium 7075-T6": {"E": 71700, "allow": 200},
    "Aluminium 6061-T6": {"E": 68900, "allow": 110},
    "Spring steel": {"E": 200000, "allow": 600},
    "Titanium Ti-6Al-4V": {"E": 114000, "allow": 400},
    "POM (acetal)": {"E": 2800, "allow": 25},
    "PLA (printed)": {"E": 3500, "allow": 15},
    "PETG (printed)": {"E": 2100, "allow": 15},
}

FLEX_COLOR = "#c7ccd1"


def _rect(sk: Sketch, x0: float, y0: float, x1: float, y1: float):
    return Polygon.from_points(sk, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


@part(
    category="Flexures",
    name="Notch hinge",
    description="Circular notch flexure hinge (a bar with two round notches leaving a thin neck); reports its rotational stiffness and safe rotation for the chosen material.",
    configurations={
        "Aluminium, 0.5 mm neck": dict(
            neck=0.5, radius=3, material="Aluminium 7075-T6"
        ),
        "Printed PETG, 1 mm neck": dict(
            neck=1.0, radius=4, material="PETG (printed)", depth=8
        ),
    },
)
class NotchHinge(Part):
    """Notch hinge: bar along X centred on the notch, extruded along +Z.

    Args:
        length: bar length.
        height: bar height (Y).
        depth: extrusion depth (Z), the hinge width.
        neck: minimum neck thickness between the notches.
        radius: notch radius.
        material: material (stiffness and allowable stress).
    """

    MATERIALS: ClassVar[dict] = MATERIALS

    def __init__(
        self,
        length: Num(min=5, max=300, step=0.5) = 40,
        height: Num(min=2, max=100, step=0.5) = 10,
        depth: Num(min=1, max=100, step=0.5) = 6,
        neck: Num(min=0.1, max=10, step=0.05) = 0.6,
        radius: Num(min=0.5, max=50, step=0.25) = 3,
        material: OneOf[MATERIALS] = "Aluminium 7075-T6",
    ):
        L, h, b, t, r = (float(v) for v in (length, height, depth, neck, radius))
        if t >= h:
            raise MechanismError("notch neck must be thinner than the bar height")
        if (h - t) / 2 > 2 * r:
            raise MechanismError(
                f"notch radius {r:g} too small to cut the bar down to a {t:g} neck "
                f"(needs >= {(h - t) / 4:g})"
            )
        if L < 2 * r + 2:
            raise MechanismError("bar too short for the notch")
        self.add_operation(
            Extrusion(_rect(Sketch(self.xy()), -L / 2, -h / 2, L / 2, h / 2), b)
        )
        for sign in (1.0, -1.0):
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), 0.0, sign * (t / 2 + r)), r),
                    b,
                    cut=True,
                )
            )
        m = MATERIALS[material]
        self.stiffness = notch_hinge_stiffness(m["E"], b, t, r)  # N·mm/rad
        # Max stress in the neck: sigma = 6 M / (b t^2) -> safe moment / k.
        safe_moment = m["allow"] * b * t * t / 6.0
        self.max_angle_deg = math.degrees(safe_moment / self.stiffness)
        self.material = material
        for name, x, normal in (("end_a", -L / 2, -1.0), ("end_b", L / 2, 1.0)):
            anchor = self.add_anchor(
                make_anchor(name, (x, 0.0, b / 2), z_axis=(normal, 0, 0))
            )
            self.add_interface(PlaneFace(name=name), anchor)
        self.add_anchor(make_anchor("pivot", (0.0, 0.0, 0.0)))
        self.paint(FLEX_COLOR)


@part(
    category="Flexures",
    name="Parallel flexure",
    description="Monolithic parallel-blade flexure guide: base and stage joined by two blades (straight-line motion without friction or backlash); reports stiffness and safe stroke for the material.",
    configurations={
        "Aluminium stage": dict(material="Aluminium 7075-T6"),
        "Printed PLA stage": dict(material="PLA (printed)", blade=1.2, depth=10),
    },
)
class ParallelFlexure(Part):
    """Parallel flexure: base block on ``y = 0 .. block``, blades up to the
    stage block; the stage moves along X.

    Args:
        width: overall width (X).
        blade_length: free blade length (Y).
        blade: blade thickness (X).
        block: base / stage block height (Y).
        depth: extrusion depth (Z).
        material: material (stiffness and allowable stress).
    """

    MATERIALS: ClassVar[dict] = MATERIALS

    def __init__(
        self,
        width: Num(min=10, max=400, step=1) = 60,
        blade_length: Num(min=5, max=300, step=1) = 40,
        blade: Num(min=0.1, max=10, step=0.05) = 0.8,
        block: Num(min=3, max=100, step=1) = 10,
        depth: Num(min=1, max=100, step=0.5) = 8,
        material: OneOf[MATERIALS] = "Aluminium 7075-T6",
    ):
        W, L, t, k, b = (float(v) for v in (width, blade_length, blade, block, depth))
        if 2 * t >= W - 2:
            raise MechanismError("blades thicker than the flexure width")
        self.add_operation(Extrusion(_rect(Sketch(self.xy()), -W / 2, 0, W / 2, k), b))
        self.add_operation(
            Extrusion(_rect(Sketch(self.xy()), -W / 2, k + L, W / 2, 2 * k + L), b)
        )
        for x0 in (-W / 2, W / 2 - t):
            self.add_operation(
                Extrusion(_rect(Sketch(self.xy()), x0, k, x0 + t, k + L), b)
            )
        m = MATERIALS[material]
        self.stiffness = parallel_flexure_stiffness(m["E"], b, t, L)  # N/mm
        # Guided blade: sigma_max = 3 E t delta / L^2.
        self.max_deflection = m["allow"] * L * L / (3 * m["E"] * t)
        self.material = material
        base = self.add_anchor(
            make_anchor("base", (0.0, 0.0, b / 2), z_axis=(0, -1, 0))
        )
        stage = self.add_anchor(
            make_anchor("stage", (0.0, 2 * k + L, b / 2), z_axis=(0, 1, 0))
        )
        self.add_interface(PlaneFace(name="base"), base)
        self.add_interface(PlaneFace(name="stage"), stage)
        self.paint(FLEX_COLOR)
