"""Servo horns (arms): single, double, cross and disc.

Horn frame: axis on +Z, bottom of the hub on ``z = 0``, the splined bore goes
``shaft_h`` deep; the arm plate is the top ``arm_t`` of the hub; arm 1 along
+X.

Anchors / interfaces: ``spline`` -> ``HornSpline`` (bore bottom, +Z down
toward the servo); ``face`` -> ``HornFace`` (top face, +Z up, +X along arm
1); ``arm_<k>_<i>`` — the arm holes, ``i = 1`` nearest the hub.
"""

from __future__ import annotations

import math
from typing import ClassVar, Dict, Literal

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import cylinder_z, hole_z, polygon_z, spline_bore
from .interfaces import HornFace, HornSpline
from .servos import SPLINES

__all__ = ["FEETECH_HORNS", "FeetechHorn", "HORN_STYLES", "ServoHorn"]

# style -> arm directions (deg) ; "disc" is a full disc.
HORN_STYLES: Dict[str, tuple] = {
    "single": (0.0,),
    "double": (0.0, 180.0),
    "cross": (0.0, 90.0, 180.0, 270.0),
    "disc": (0.0, 90.0, 180.0, 270.0),
    # small round horn, 4 screws on a bolt circle at 45 deg (the Sesame femur's
    # horn lobe: 15 mm lobe, 4 x 1.6 mm holes on a 5.6 mm radius)
    "round4": (45.0, 135.0, 225.0, 315.0),
}

_DEFAULT_ARM = {"21T": 15.0, "25T": 21.0}
_DEFAULT_BOLT_CIRCLE = {"21T": 5.6, "25T": 8.0}
_DISC_STYLES = ("disc", "round4")
WHITE = "#f4f4f2"


@part(
    category="Servos",
    name="Servo horn",
    configurations={
        "Micro double arm": dict(style="double", spline="21T"),
        "Micro cross": dict(style="cross", spline="21T"),
        "Standard disc": dict(style="disc", spline="25T"),
        "Micro round 4-hole (Sesame)": dict(style="round4", spline="21T"),
    },
)
class ServoHorn(Part):
    """Plastic / aluminium servo horn pressed on a splined output.

    Estimated: arm taper, arm thickness, hole diameters and pitch (2.5 mm),
    hub height, counterbore — typical of the plastic horns shipped with
    SG90 / MG996R servos, not a vendor drawing.

    Args:
        style: arm layout (single, double, cross, a full disc, or a small
            round horn with four screws on a bolt circle).
        spline: output spline it fits (21T micro, 25T standard / STS).
        arm_length: hub centre to the outermost hole (radius for a disc, the
            bolt-circle radius for round4); 0 = the spline default.
    """

    STYLES: ClassVar[Dict] = HORN_STYLES

    def __init__(
        self,
        style: Literal["single", "double", "cross", "disc", "round4"] = "double",
        spline: OneOf[SPLINES] = "21T",
        arm_length: Num(min=0, max=40, step=0.5) = 0,
    ):
        if style not in self.STYLES:
            raise ValueError(
                f"Unknown horn style {style!r}; one of {list(self.STYLES)}"
            )
        if spline not in SPLINES:
            raise KeyError(f"Unknown spline {spline!r}; one of {list(SPLINES)}")
        sp = SPLINES[spline]
        default = _DEFAULT_BOLT_CIRCLE if style == "round4" else _DEFAULT_ARM
        L = float(arm_length or default[spline])
        hub_d, hub_h = sp["hub_d"], sp["hub_h"]
        if L < hub_d / 2.0 + 2.0:
            raise ValueError(f"arm_length {L} shorter than the {spline} hub")
        arm_t = 1.6 if spline == "21T" else 2.5
        hole_d = 1.2 if spline == "21T" else 2.2
        z0 = hub_h - arm_t
        cylinder_z(self, 0.0, 0.0, hub_d, 0.0, hub_h)
        if style == "round4":
            hole_d = 1.6 if spline == "21T" else 2.2
        if style in _DISC_STYLES:
            cylinder_z(self, 0.0, 0.0, 2.0 * L + hole_d + 3.0, z0, hub_h)
        for ang in self.STYLES[style]:
            a = math.radians(ang)
            if style not in _DISC_STYLES:
                # tapered arm: hub width at the root, narrower at the tip
                w0, w1 = hub_d * 0.8, hole_d + 2.6
                ux, uy = math.cos(a), math.sin(a)
                px, py = -uy, ux
                tip = L + hole_d / 2.0 + 1.0
                pts = [
                    (px * w0 / 2, py * w0 / 2),
                    (ux * tip + px * w1 / 2, uy * tip + py * w1 / 2),
                    (ux * tip - px * w1 / 2, uy * tip - py * w1 / 2),
                    (-px * w0 / 2, -py * w0 / 2),
                ]
                polygon_z(self, pts, z0, hub_h)
                cylinder_z(self, ux * tip * 0.97, uy * tip * 0.97, w1, z0, hub_h)
            n_holes = (
                1 if style == "round4" else max(1, int((L - hub_d / 2.0 - 1.0) // 2.5))
            )
            for i in range(n_holes):
                r = L - i * 2.5
                x, y = r * math.cos(a), r * math.sin(a)
                hole_z(self, x, y, hole_d, z0, hub_h)
                k = self.STYLES[style].index(ang) + 1
                self.add_anchor(make_anchor(f"arm_{k}_{n_holes - i}", (x, y, hub_h)))
        # Serrated bore (same tooth count as the output), the horn screw's
        # clearance hole and its head counterbore in the top of the hub.
        spline_bore(self, 0.0, 0.0, sp, 0.0, sp["shaft_h"])
        clear = 2.2 if spline == "21T" else 3.2
        hole_z(self, 0.0, 0.0, clear, 0.0, hub_h)
        head = 3.8 if spline == "21T" else 5.5
        hole_z(
            self, 0.0, 0.0, head, hub_h - min(1.2, hub_h - sp["shaft_h"] - 0.3), hub_h
        )
        self.paint(WHITE)

        self.style, self.spline, self.arm_length = style, spline, L
        self.hub_h = float(hub_h)
        bore = self.add_anchor(
            make_anchor("spline", (0.0, 0.0, sp["shaft_h"]), z_down=True)
        )
        self.add_interface(HornSpline(spline=spline), bore)
        face = self.add_anchor(make_anchor("face", (0.0, 0.0, hub_h)))
        self.add_interface(HornFace(spline=spline, style=style), face)


# Feetech STS3215 aluminium disc horns, measured on the horn meshes shipped
# with Open Duck Mini v2 (apirrone/Open_Duck_Mini, robots/open_duck_mini_v2,
# 2026-12-09). Drive: 3 mm disc on a 2.05 mm hub (5.05 overall) with a 25T
# bore; idler: plain 3.1 mm disc on a 6.1 mm bearing bore. Both: 4 x 2.5 mm
# holes on a 14 mm bolt circle. Estimated: drive hub diameter (the 25T hub).
FEETECH_HORNS: Dict[str, Dict] = {
    "drive": dict(d=20.0, disc_t=3.0, hub_h=2.05, center_d=3.2, bore_d=None),
    "idler": dict(d=20.0, disc_t=3.1, hub_h=0.0, center_d=6.1, bore_d=6.1),
}


@part(
    category="Servos",
    name="Feetech disc horn",
    description="Feetech STS3215 aluminium disc horn: 20 mm disc, 4 x 2.5 mm holes on a 14 mm circle (drive on the 25T output, idler on the passive hub).",
    configurations={k: dict(kind=k) for k in FEETECH_HORNS},
)
class FeetechHorn(Part):
    """Aluminium disc horn of a Feetech STS bus servo. Horn frame as
    :class:`ServoHorn`: axis +Z, hub bottom on ``z = 0``.

    ``drive``: splined (25T) hub under the disc; ``spline`` (``HornSpline``)
    seats on the servo ``output``, ``face`` (``HornFace``) on top.
    ``idler``: flat disc with a 6.1 mm bore; ``bore`` (+Z down) goes on the
    servo ``idler`` anchor, ``face`` on top. ``hole_1..4``: the 2.5 mm
    holes (M2.5 / M2 screws into the link), on +X, +Y, -X, -Y.

    Args:
        kind: ``drive`` or ``idler``.
    """

    TABLE: ClassVar[Dict] = FEETECH_HORNS

    def __init__(self, kind: OneOf[FEETECH_HORNS] = "drive"):
        if kind not in self.TABLE:
            raise KeyError(f"Unknown Feetech horn {kind!r}; one of {list(self.TABLE)}")
        h = self.TABLE[kind]
        top = h["hub_h"] + h["disc_t"]
        cylinder_z(self, 0.0, 0.0, h["d"], h["hub_h"] - (0.01 if h["hub_h"] else 0.0), top)
        sp = SPLINES["25T"]
        if kind == "drive":
            cylinder_z(self, 0.0, 0.0, sp["hub_d"], 0.0, h["hub_h"])
            spline_bore(self, 0.0, 0.0, sp, 0.0, min(sp["shaft_h"], top - 1.0))
        hole_z(self, 0.0, 0.0, h["center_d"], 0.0, top)
        for i, ang in enumerate((0.0, 90.0, 180.0, 270.0), start=1):
            a = math.radians(ang)
            x, y = 7.0 * math.cos(a), 7.0 * math.sin(a)
            hole_z(self, x, y, 2.5, h["hub_h"], top)
            self.add_anchor(make_anchor(f"hole_{i}", (x, y, top)))
        self.paint("#b9bcc1")
        self.kind, self.thickness, self.diameter = kind, float(top), h["d"]
        if kind == "drive":
            depth = min(sp["shaft_h"], top - 1.0)
            bore = self.add_anchor(make_anchor("spline", (0.0, 0.0, depth), z_down=True))
            self.add_interface(HornSpline(spline="25T"), bore)
        else:
            self.add_anchor(make_anchor("bore", (0.0, 0.0, 0.0), z_down=True))
        face = self.add_anchor(make_anchor("face", (0.0, 0.0, top)))
        self.add_interface(HornFace(spline="25T", style="disc"), face)

    def __bom__(self) -> Dict:
        return {
            "part_number": f"STS3215 aluminium {self.kind} horn",
            "designation": f"Feetech aluminium disc horn, {self.kind}, 20 mm",
            "procurement": "buy",
            "category": "Servos",
            "notes": "ships with the STS3215 servo (no separate purchase)",
            "exclude": True,
        }
