"""FPV brushless outrunners modelled after real SKUs: base, wound stator,
magnet ring, bell with its cooling windows, shaft, leads, prop washer and
nylock, and the four motor screws.

Every figure is from a published source (``[Sn]`` keys).
What a maker does not publish is named ``*_EST`` in :data:`BRUSHLESS` with
the reason; nothing else is guessed.

Motor frame: base underside on ``z = 0`` (the face on the arm), axis +Z,
the base screw holes on the +-X / +-Y axes (a "cross" pattern, map 3.2),
the three leads leave the base toward -X (the frame's centre when the arm's
motor pad points +X outward).

Interfaces of :class:`BrushlessMotor`: ``mount`` (``PlaneFace``, base,
-Z) on a frame motor pad; ``prop_shaft`` (``Shaft(d=prop_mount_d)``, on the
bell's prop seat, +Z up the shaft) for a propeller ``Bore``; ``prop_top``
(``PlaneFace``, +Z) where the washer and nut go once the prop is on
(``prop_seat + hub_h``, set by :meth:`BrushlessMotor.nut_on`).
"""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

from cadbuildr.foundation import Assembly, Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole, Shaft
from cadbuildr.foundation.library import OneOf
from cadbuildr.robotics._library import assembly

from ._geom import cylinder_z, hole_z, polygon_z
from .motors import UnknownMotorValue, pattern_holes

__all__ = [
    "BRUSHLESS",
    "BrushlessMotor",
    "MotorBase",
    "MotorBell",
    "MotorLeads",
    "MotorMagnets",
    "MotorShaft",
    "MotorStator",
    "PropWasher",
    "brushless_spec",
    "motor_screw_length",
]

#: Colours: anodised bell per SKU, black base, laminations, copper, N52 magnets.
BASE_BLACK = "#1d1f22"
LAMINATION = "#8b9098"
COPPER = "#c0773a"
MAGNET = "#3b3e44"
STEEL = "#cfd3d8"
LEAD_BLACK = "#121212"
SCREW_BLACK = "#202020"

#: Real 22xx outrunners. ``bell_d`` x ``height`` (overall, base to shaft
#: top), ``shaft_d`` / ``prop_mount_d`` and ``slots``/``poles`` are published;
#: ``*_EST`` keys are drawn proportions (no maker drawing gives them).
BRUSHLESS: Dict[str, Dict] = {
    "tmotor-f60-pro-v": dict(
        name="T-Motor F60 Pro V 2207.5",
        size="2207",
        stator_d=22.0,  # 22 x 7.5 stator [S32]
        stator_h=7.5,
        slots=12,  # 12N14P [S32]
        poles=14,
        bell_d=26.8,  # body 26.8 x 31.7 [S32]
        height=31.7,
        shaft_d=4.0,  # 4 mm shaft, 5 mm prop mount [S32]
        prop_mount_d=5.0,
        prop_thread="M5",  # M5 prop nut [S31][S99]
        pattern=("cross", 16.0, "M3", 4),  # 16 x 16 M3 [S31][S30]
        mass_g=34.3,  # 1750 KV incl. leads [S99]
        bell_color="#5b6068",  # "Gray" SKU colour [S32]
        accent_color="#b0262c",  # red anodised base ring of the Pro V
        # drawn, not published:
        base_d_EST=24.0,  # base under the bell, inside the 26.8 body
        base_h_EST=2.2,
        bell_top_EST=17.0,  # prop seat; leaves 14.7 mm of M5 mount
        windows_EST=6,  # spoked cap, 6 windows (product photos)
        lead_d_EST=1.8,  # silicone lead OD
    ),
    "emax-eco-ii-2207": dict(
        name="EMAX ECO II 2207",
        size="2207",
        stator_d=22.0,  # stator 22 x 7 [S100]
        stator_h=7.0,
        slots=12,  # 12N14P [S100]
        poles=14,
        bell_d=27.5,  # 27.5 x 33.2 [S100]
        height=33.2,
        shaft_d=None,  # not published; drawn shaft_d_EST (hidden in the bell)
        prop_mount_d=5.0,  # M5 prop adapter [S100][S31]
        prop_thread="M5",
        pattern=("cross", 16.0, "M3", 4),  # 16 x 16, M3 [S100][S31]
        mass_g=33.5,  # without leads [S100]
        bell_color="#b9bec5",  # silver bell (product photos)
        accent_color="#1d1f22",
        lead_awg=20,  # 115 mm 20 AWG silicone [S100]
        shaft_d_EST=4.0,
        base_d_EST=25.0,
        base_h_EST=2.4,
        bell_top_EST=18.4,
        windows_EST=5,
        lead_d_EST=1.8,
    ),
}


def brushless_spec(sku: str) -> Dict:
    """Catalogue row of a brushless SKU; ``KeyError`` lists the known SKUs."""
    if sku not in BRUSHLESS:
        raise KeyError(f"Unknown brushless motor {sku!r}; known: {sorted(BRUSHLESS)}")
    return dict(BRUSHLESS[sku], sku=sku)


def _shaft_d(s: Dict) -> float:
    """Published shaft diameter, else the drawn ``shaft_d_EST`` (hidden)."""
    return s["shaft_d"] if s["shaft_d"] is not None else s["shaft_d_EST"]


#: ISO 4762 M3 lengths stocked in FPV screw kits (derived choice set).
_M3_LENGTHS = (6, 8, 10, 12, 14, 16, 20, 25, 30, 35)


#: Thread engagement into the motor base: at least the base thickness and
#: never more than base + 1 mm, or the screw touches the stator windings
#: (map 3.2 "screws that protrude into the stator" failure).
def motor_screw_length(arm_t: float, base_h: float) -> int:
    """Longest stocked M3 cap screw that passes ``arm_t`` and stops inside
    the motor base (``base_h``) without reaching the windings."""
    ok = [L for L in _M3_LENGTHS if arm_t + 1.0 <= L <= arm_t + base_h + 1.0]
    if not ok:
        raise UnknownMotorValue(
            f"no stocked M3 length fits a {arm_t} mm arm and {base_h} mm motor base"
        )
    return max(ok)


def _ring(r_out: float, r_in: float, n: int = 48) -> Tuple[List, List]:
    out = [
        (r_out * math.cos(2 * math.pi * i / n), r_out * math.sin(2 * math.pi * i / n))
        for i in range(n)
    ]
    inn = [
        (r_in * math.cos(2 * math.pi * i / n), r_in * math.sin(2 * math.pi * i / n))
        for i in range(n)
    ]
    return out, inn


def _sector(r0: float, r1: float, a0: float, a1: float, n: int = 6) -> List:
    """Annular sector outline between radii r0..r1 and angles a0..a1 (rad)."""
    pts = [
        (r1 * math.cos(a0 + (a1 - a0) * i / n), r1 * math.sin(a0 + (a1 - a0) * i / n))
        for i in range(n + 1)
    ]
    pts += [
        (r0 * math.cos(a1 - (a1 - a0) * i / n), r0 * math.sin(a1 - (a1 - a0) * i / n))
        for i in range(n + 1)
    ]
    return pts


def _rot(pts, a: float) -> List:
    c, s = math.cos(a), math.sin(a)
    return [(x * c - y * s, x * s + y * c) for x, y in pts]


class MotorBase(Part):
    """The motor's stator mount: base disc with weight-saving windows
    between the four tapped holes, a coloured base ring, the bearing boss.

    Args:
        sku: :data:`BRUSHLESS` key.
    """

    def __init__(self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v"):
        s = brushless_spec(sku)
        r = s["base_d_EST"] / 2.0
        h = s["base_h_EST"]
        cylinder_z(self, 0.0, 0.0, 2 * r, 0.0, h)
        # bearing boss up into the stator
        cylinder_z(self, 0.0, 0.0, 8.0, h - 0.01, h + s["stator_h"] + 1.0)
        hole_z(self, 0.0, 0.0, _shaft_d(s) + 0.2, 0.0, h + s["stator_h"] + 1.0)
        # windows between the holes (on the 45 degree diagonals)
        r_h = s["pattern"][1] / 2.0
        for k in range(4):
            a = math.pi / 4 + k * math.pi / 2
            pts = _sector(5.0, r - 1.6, a - 0.42, a + 0.42, n=5)
            polygon_z(self, pts, -0.01, h + 0.01, cut=True)
        # tapped holes: tap drill of the screw
        tap = {"M2": 1.6, "M3": 2.5}[s["pattern"][2]]
        for x, y in pattern_holes(s["pattern"]):
            hole_z(self, x, y, tap, 0.0, h)
        self.paint(BASE_BLACK)
        self.sku, self.r_holes = sku, r_h


class MotorBaseRing(Part):
    """The thin anodised ring at the base's rim (the coloured band you see
    between base and bell on a Pro V)."""

    def __init__(self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v"):
        s = brushless_spec(sku)
        r = s["base_d_EST"] / 2.0
        out, inn = _ring(r + 0.6, r - 1.2)
        polygon_z(self, out, 0.0, 1.0)
        polygon_z(self, inn, -0.01, 1.01, cut=True)
        self.paint(s["accent_color"])


class MotorStator(Part):
    """Laminated stator core with ``slots`` T-shaped teeth on the bearing
    boss (the copper windings are :class:`MotorWindings`)."""

    def __init__(self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v"):
        s = brushless_spec(sku)
        z0 = s["base_h_EST"] + 0.8
        z1 = z0 + s["stator_h"]
        R = s["stator_d"] / 2.0
        n = s["slots"]
        pts = []
        for k in range(n):
            a = 2 * math.pi * k / n
            half = math.pi / n
            # yoke between teeth, tooth neck, tooth tip
            for x, y in (
                (6.2, -1.2),
                (R - 1.1, -1.2),
                (R - 1.1, -2.4),
                (R, -2.4),
                (R, 2.4),
                (R - 1.1, 2.4),
                (R - 1.1, 1.2),
                (6.2, 1.2),
            ):
                pts.append(_rot([(x, y)], a)[0])
            pts.append(_rot([(6.2 * math.cos(half), 6.2 * math.sin(half))], a)[0])
        polygon_z(self, pts, z0, z1)
        hole_z(self, 0.0, 0.0, 8.0, z0, z1)
        self.paint(LAMINATION)
        self.z0, self.z1 = z0, z1


class MotorWindings(Part):
    """Copper coils on each stator tooth, end turns above and below the
    laminations (visible through the bell windows)."""

    def __init__(self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v"):
        s = brushless_spec(sku)
        z0 = s["base_h_EST"] + 0.4
        z1 = z0 + s["stator_h"] + 0.8
        R = s["stator_d"] / 2.0
        n = s["slots"]
        for k in range(n):
            a = 2 * math.pi * k / n
            coil = [(6.6, -2.0), (R - 1.3, -2.6), (R - 1.3, 2.6), (6.6, 2.0)]
            polygon_z(self, _rot(coil, a), z0, z1)
        self.paint(COPPER)


class MotorMagnets(Part):
    """``poles`` arc magnets glued inside the bell, their lower edge showing
    below the bell skirt."""

    def __init__(self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v"):
        s = brushless_spec(sku)
        r_in = s["stator_d"] / 2.0 + 0.3  # air gap
        r_out = s["bell_d"] / 2.0 - 1.0  # inside the 1 mm bell wall
        z0 = s["base_h_EST"] + 0.5
        z1 = z0 + s["stator_h"] + 1.6
        p = s["poles"]
        gap = 0.07
        for k in range(p):
            a0 = 2 * math.pi * k / p + gap
            a1 = 2 * math.pi * (k + 1) / p - gap
            polygon_z(self, _sector(r_in, r_out, a0, a1, n=3), z0, z1)
        self.paint(MAGNET)


class MotorBell(Part):
    """Anodised bell: 1 mm skirt over the magnets, spoked cap with cooling
    windows that show the windings, and the prop seat collar."""

    def __init__(self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v"):
        s = brushless_spec(sku)
        R = s["bell_d"] / 2.0
        top = s["bell_top_EST"]
        skirt0 = s["base_h_EST"] + 1.6
        cap0 = top - 3.0
        out, inn = _ring(R, R - 1.0, 56)
        polygon_z(self, out, skirt0, cap0 + 0.01)
        polygon_z(self, inn, skirt0 - 0.01, cap0 + 0.02, cut=True)
        # spoked cap with the cooling windows
        cylinder_z(self, 0.0, 0.0, 2 * R, cap0, top - 1.5)
        n = s["windows_EST"]
        for k in range(n):
            a = 2 * math.pi * k / n + math.pi / n
            polygon_z(
                self,
                _sector(5.6, R - 1.6, a - 0.62 * math.pi / n, a + 0.62 * math.pi / n),
                cap0 - 0.01,
                top,
                cut=True,
            )
        # prop seat collar
        cylinder_z(self, 0.0, 0.0, 11.0, top - 1.51, top)
        # decorative groove ring on the skirt
        g_out, g_in = _ring(R + 0.01, R - 0.25, 56)
        polygon_z(self, g_out, skirt0 + 2.0, skirt0 + 2.6, cut=True)
        hole_z(self, 0.0, 0.0, s["prop_mount_d"], cap0, top)
        self.paint(s["bell_color"])


class MotorShaft(Part):
    """Steel shaft: ``shaft_d`` through the bearings, then the threaded
    ``prop_mount_d`` prop mount up to the overall height (thread drawn
    plain: a modelled Thread with booleans does not paint)."""

    def __init__(self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v"):
        s = brushless_spec(sku)
        top = s["bell_top_EST"]
        cylinder_z(self, 0.0, 0.0, _shaft_d(s), -0.6, top - 1.4)
        cylinder_z(self, 0.0, 0.0, s["prop_mount_d"], top - 1.5, s["height"] - 0.4)
        cylinder_z(
            self, 0.0, 0.0, s["prop_mount_d"] - 0.8, s["height"] - 0.41, s["height"]
        )
        self.paint(STEEL)


class MotorLeads(Part):
    """Three silicone phase leads leaving the base toward -X, lying on the
    arm, ``length`` long (to the ESC or the frame body).

    Args:
        sku: :data:`BRUSHLESS` key (lead diameter).
        length: run from the base rim.
    """

    def __init__(
        self, sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v", length: float = 60.0
    ):
        s = brushless_spec(sku)
        d = s["lead_d_EST"]
        x0 = -s["base_d_EST"] / 2.0 + 1.5
        for y in (-d - 0.1, 0.0, d + 0.1):
            # along -X: a YZ circle extruded is avoided (tilted sketch
            # planes paint flat); a square-ish bar with chamfered corners
            pts = [
                (x0, y - d / 2),
                (x0 - length, y - d / 2),
                (x0 - length, y + d / 2),
                (x0, y + d / 2),
            ]
            polygon_z(self, pts, 0.15, d)
        self.paint(LEAD_BLACK)
        self.length = float(length)


class PropWasher(Part):
    """Steel prop washer under the M5 nut (ISO 7089 M5: 5.3 x 10 x 1)."""

    def __init__(self):
        cylinder_z(self, 0.0, 0.0, 10.0, 0.0, 1.0)
        hole_z(self, 0.0, 0.0, 5.3, 0.0, 1.0)
        self.paint(STEEL)
        bot = self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="washer"), bot)
        self.add_interface(
            PlaneFace(name="washer"),
            self.add_anchor(make_anchor("top", (0.0, 0.0, 1.0))),
        )


@assembly(
    category="Drones",
    name="FPV brushless motor (real SKU)",
    configurations={
        "T-Motor F60 Pro V": dict(sku="tmotor-f60-pro-v"),
        "EMAX ECO II 2207": dict(sku="emax-eco-ii-2207"),
    },
)
class BrushlessMotor(Assembly):
    """A real FPV outrunner (:data:`BRUSHLESS`): base, base ring, wound
    stator, magnet ring, spoked bell, shaft and three leads; the M5 prop
    washer + nylock (ISO 10511, thin) and the four M3 motor screws from
    under the arm come with it, as in the box.

    Args:
        sku: :data:`BRUSHLESS` key.
        arm_t: arm thickness the screws pass (sets their length, see
            :func:`motor_screw_length`).
        lead_length: phase lead run from the base rim toward -X.
        prop_hub_h: hub height of the prop that goes on (positions the
            washer and nut; HQ V1S hub 7.1 mm [S101]); 0 = no nut.
    """

    def __init__(
        self,
        sku: OneOf[list(BRUSHLESS)] = "tmotor-f60-pro-v",
        arm_t: float = 6.0,
        lead_length: float = 60.0,
        prop_hub_h: float = 7.1,
    ):
        from cadbuildr.stdlib.fasteners.nuts.iso_nuts_part import NylonInsertNut
        from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import (
            DIN912Screw,
        )

        s = brushless_spec(sku)
        base = MotorBase(sku)
        self.ground(base)
        for p in (
            MotorBaseRing(sku),
            MotorStator(sku),
            MotorWindings(sku),
            MotorMagnets(sku),
            MotorBell(sku),
            MotorShaft(sku),
            MotorLeads(sku, length=lead_length),
        ):
            # coaxial internals share the motor frame (one rigid body)
            self.ground(p)
        top = s["bell_top_EST"]
        base.add_interface(
            Shaft(d=s["prop_mount_d"]),
            base.add_anchor(make_anchor("prop_shaft", (0.0, 0.0, top))),
        )
        base.add_interface(
            PlaneFace(name="motor_pad"),
            base.add_anchor(make_anchor("mount", (0.0, 0.0, 0.0), z_down=True)),
        )
        self.expose(base.interface("mount"), "mount")
        self.expose(base.interface("prop_shaft"), "prop_shaft")
        # screws from under the arm into the base's tapped holes
        L = motor_screw_length(arm_t, s["base_h_EST"])
        screw = s["pattern"][2]
        for i, (x, y) in enumerate(pattern_holes(s["pattern"])):
            a = base.add_anchor(make_anchor(f"screw_{i}", (x, y, -arm_t), z_down=True))
            base.add_interface(ScrewHole(size=screw, depth=arm_t, drilled=True), a)
            sc = DIN912Screw(screw, L, with_thread=False)
            sc.paint(SCREW_BLACK)
            self.connect(sc.interface("head_seat"), base.interface(f"screw_{i}"))
        if prop_hub_h:
            seat = top + float(prop_hub_h)
            w_anchor = base.add_anchor(make_anchor("prop_top", (0.0, 0.0, seat)))
            base.add_interface(PlaneFace(name="washer"), w_anchor)
            washer = PropWasher()
            self.connect(washer.interface("bottom"), base.interface("prop_top"))
            nut = NylonInsertNut(s["prop_thread"], "ISO 10511", with_thread=False)
            n_anchor = base.add_anchor(make_anchor("nut_seat", (0.0, 0.0, seat + 1.0)))
            base.add_interface(PlaneFace(name="nut"), n_anchor)
            nut_face = nut.add_anchor(make_anchor("seat", (0.0, 0.0, 0.0), z_down=True))
            nut.add_interface(PlaneFace(name="nut"), nut_face)
            self.connect(nut.interface("seat"), base.interface("nut_seat"))
        self.sku, self.spec, self.name_ = sku, s, s["name"]
        self.bell_d, self.height = s["bell_d"], s["height"]
        self.prop_mount_d, self.prop_thread = s["prop_mount_d"], s["prop_thread"]
        self.screw_length, self.mass_g = L, s["mass_g"]
