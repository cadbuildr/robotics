"""Servo brackets: mount plate, multi-function cradle, horn L-bracket, U-bracket.

Our own bracket designs (printed or 2.5 mm aluminium; no vendor drawing):
every bracket is sized from a servo model (:data:`~.servos.SERVOS` /
:data:`~.servos.BUS_SERVOS`), so changing ``model`` resizes the pocket, the
ear holes and the clearances. Frames are documented per class; all faces
follow the outward-normal convention of :mod:`.interfaces`.
"""

from __future__ import annotations

import math
from typing import Dict, Literal

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import box, cylinder_z, hole_z, rounded_box
from .interfaces import HornMount, SensorMount, ServoPocket
from .servos import BUS_SERVOS, SERVOS, SPLINES, ear_holes, servo_spec

__all__ = [
    "ALL_SERVOS",
    "HornBracket",
    "ServoBracket",
    "ServoMountPlate",
    "UBracket",
    "horn_face_height",
]

ALL_SERVOS: Dict[str, Dict] = {**SERVOS, **BUS_SERVOS}
PRINTED = "#f2a01e"
ALUMINIUM = "#c3c7cd"
CLEAR = 0.3  # pocket clearance per side


def horn_face_height(spec: Dict) -> float:
    """Height of a seated horn's top face above the servo case bottom."""
    sp = SPLINES[spec["spline"]]
    return spec["body_h"] + spec["boss_h"] + sp["hub_h"]


def _eared(spec: Dict) -> bool:
    return "ear_span" in spec


def _footprint_x(spec: Dict) -> float:
    return spec["ear_span"] if _eared(spec) else spec["body_l"]


def _servo_cut(part, spec: Dict, cx: float, t: float, z0: float = 0.0) -> None:
    """Pocket for an eared servo (body cut-out + ear holes) or the clearance
    holes of a bus servo's tapped pattern, in a plate ``z0..z0+t``."""
    if _eared(spec):
        box(
            part,
            cx,
            0.0,
            spec["body_l"] + 2 * CLEAR,
            spec["body_w"] + 2 * CLEAR,
            z0 - 0.01,
            z0 + t + 0.01,
            cut=True,
        )
        for hx, hy in ear_holes(spec):
            hole_z(part, cx + hx, hy, spec["ear_hole_d"] * 0.85, z0, z0 + t)
    else:
        px, py = spec["mount_pitch_x"] / 2.0, spec["mount_pitch_y"] / 2.0
        for x in (cx - px, cx + px):
            for y in (-py, py):
                hole_z(part, x, y, 2.4, z0, z0 + t)
        # clearance for the bottom idler hub
        hole_z(part, cx + spec["shaft_dx"], 0.0, 10.0, z0, z0 + t)


@part(
    category="Brackets",
    name="Servo mount plate",
    configurations={
        "SG90 pan base": dict(model="SG90", legs=True),
        "MG996R plate": dict(model="MG996R"),
        "STS3215 plate": dict(model="STS3215"),
    },
)
class ServoMountPlate(Part):
    """Flat plate a servo drops into (ears on top), with four M3 corner holes.

    Frame: plate on ``z = 0..thickness``, the servo **output axis on the
    origin** (+Z). ``legs=True`` adds four corner legs so the plate stands on
    a deck with the servo hanging inside (a pan base).

    Interfaces: ``servo`` ServoPocket (top face); ``base`` PlaneFace (bottom
    of the plate or of the legs); ``mount_1..4`` M3 ScrewHoles (group
    ``mount``); bus servos also get ``servo_screw_1..4`` (group
    ``servo_screws``, under the plate).

    Args:
        model: servo the pocket is cut for.
        thickness: plate thickness.
        margin: plate border around the servo footprint.
        legs: stand the plate on corner legs tall enough for the servo case.
    """

    def __init__(
        self,
        model: OneOf[ALL_SERVOS] = "SG90",
        thickness: Num(min=1.5, max=8, step=0.5) = 3,
        margin: Num(min=3, max=30, step=1) = 7,
        legs: bool = False,
    ):
        spec = servo_spec(model)
        t = float(thickness)
        dx = spec["shaft_dx"]
        cx = -dx  # case centre: the output lands on the origin
        lx = _footprint_x(spec) + 2 * margin
        ly = spec["body_w"] + 2 * margin + 6.0
        rounded_box(self, cx, 0.0, lx, ly, 3.0, 0.0, t)
        _servo_cut(self, spec, cx, t)
        leg_h = (
            (spec["ear_z"] + 1.5) if (legs and _eared(spec)) else (6.0 if legs else 0.0)
        )
        corners = [
            (cx + sx * (lx / 2.0 - 4.0), sy * (ly / 2.0 - 4.0))
            for sx in (-1, 1)
            for sy in (-1, 1)
        ]
        for x, y in corners:
            if leg_h:
                cylinder_z(self, x, y, 8.0, -leg_h, 0.01)
            hole_z(self, x, y, 3.2, -leg_h, t)
        self.paint(PRINTED)

        self.model, self.thickness, self.leg_height = model, t, leg_h
        pocket = self.add_anchor(make_anchor("servo", (cx, 0.0, t)))
        self.add_interface(ServoPocket(frame=spec["frame"]), pocket)
        base = self.add_anchor(make_anchor("base", (0.0, 0.0, -leg_h), z_down=True))
        self.add_interface(PlaneFace(name="base"), base)
        for i, (x, y) in enumerate(corners, start=1):
            a = self.add_anchor(make_anchor(f"mount_{i}", (x, y, t)))
            self.add_interface(
                ScrewHole(size="M3", depth=t + leg_h, drilled=True), a, group="mount"
            )
        if not _eared(spec):
            px, py = spec["mount_pitch_x"] / 2.0, spec["mount_pitch_y"] / 2.0
            k = 0
            for x in (cx - px, cx + px):
                for y in (-py, py):
                    k += 1
                    a = self.add_anchor(
                        make_anchor(f"servo_screw_{k}", (x, y, 0.0), z_down=True)
                    )
                    self.add_interface(
                        ScrewHole(size=spec["mount_size"], depth=t, drilled=True),
                        a,
                        group="servo_screws",
                    )


@part(
    category="Brackets",
    name="Servo cradle (multi-function bracket)",
    configurations={
        "SG90 tilt cradle": dict(model="SG90"),
        "MG996R cradle": dict(model="MG996R"),
    },
)
class ServoBracket(Part):
    """Multi-function bracket: a wall the servo's ears land on and a floor
    along the case side, so the servo lies on its side on a horn or a deck.

    Frame: the wall on ``z = 0..thickness`` (servo output axis on the origin,
    +Z), the floor on the ``-Y`` side of the case, under the wall.

    Interfaces: ``servo`` ServoPocket (wall top); ``horn`` HornMount (floor
    outside face, centred under the output axis, +X along the case) to ride
    on another servo's horn; ``floor`` PlaneFace (same face, to sit on a
    deck); ``floor_1..2`` M3 ScrewHoles (group ``floor``).

    Args:
        model: eared servo the wall is cut for.
        thickness: wall and floor thickness.
    """

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        thickness: Num(min=1.5, max=6, step=0.5) = 2.5,
    ):
        if model not in SERVOS:
            raise KeyError(f"ServoBracket needs an eared servo; got {model!r}")
        spec = SERVOS[model]
        t = float(thickness)
        dx = spec["shaft_dx"]
        cx = -dx
        lx = spec["ear_span"] + 8.0
        ly = spec["body_w"] + 12.0
        rounded_box(self, cx, 0.0, lx, ly, 2.0, 0.0, t)
        _servo_cut(self, spec, cx, t)
        # floor along the case side (y = -fy - t .. -fy), under the wall
        fy = spec["body_w"] / 2.0 + CLEAR + 0.5
        depth = spec["ear_z"] + 2.0
        z_lo = t - depth
        box(self, cx, z_lo / 2.0 + t / 2.0, lx, depth, fy, fy + t, plane="xz")
        z_m = (z_lo + t) / 2.0
        hub = SPLINES[spec["spline"]]["hub_d"]
        for x in (0.0,):
            # horn screw hole through the floor (xz sketch extrudes along -Y)
            hole_z(self, x, z_m, 3.0 if hub > 8 else 2.2, fy, fy + t, plane="xz")
        floor_holes = [(cx - lx / 2.0 + 5.0, z_m), (cx + lx / 2.0 - 5.0, z_m)]
        for x, z in floor_holes:
            hole_z(self, x, z, 3.2, fy, fy + t, plane="xz")
        self.paint(ALUMINIUM)

        self.model, self.thickness = model, t
        pocket = self.add_anchor(make_anchor("servo", (cx, 0.0, t)))
        self.add_interface(ServoPocket(frame=spec["frame"]), pocket)
        down = dict(z_axis=(0.0, -1.0, 0.0), x_axis=(1.0, 0.0, 0.0))
        horn = self.add_anchor(make_anchor("horn", (0.0, -fy - t, z_m), **down))
        self.add_interface(HornMount(spline=spec["spline"]), horn)
        floor = self.add_anchor(make_anchor("floor", (0.0, -fy - t, z_m), **down))
        self.add_interface(PlaneFace(name="floor"), floor)
        for i, (x, z) in enumerate(floor_holes, start=1):
            a = self.add_anchor(
                make_anchor(
                    f"floor_{i}",
                    (x, -fy, z),
                    z_axis=(0.0, 1.0, 0.0),
                    x_axis=(1.0, 0.0, 0.0),
                )
            )
            self.add_interface(
                ScrewHole(size="M3", depth=t, drilled=True), a, group="floor"
            )


@part(
    category="Brackets",
    name="Horn L-bracket",
    configurations={
        "SG90 HC-SR04 tilt": dict(spline="21T", front="hc-sr04"),
        "Micro plain": dict(spline="21T", front="plain"),
    },
)
class HornBracket(Part):
    """L-bracket screwed on a horn: an arm on the horn face and a front plate
    beyond it (a tilt head, a sensor or camera carrier).

    Frame: arm on ``z = 0..thickness`` over the horn (``horn`` anchor at the
    origin, facing -Z), reaching ``reach`` along +X to a front plate standing
    on ``z = 0..height``.

    Interfaces: ``horn`` HornMount; ``front`` PlaneFace (front plate outer
    face, +X); with ``front="hc-sr04"`` the front plate has the two
    transducer windows and a ``sensor`` SensorMount(HC-SR04) on its inner
    face instead (the board sits behind the plate, looking through).

    Args:
        spline: horn spline the arm is drilled for (21T micro, 25T standard).
        reach: horn axis to the front plate.
        height: front plate height along the horn axis.
        thickness: arm and plate thickness.
        front: plain plate, or windows + mount for an HC-SR04 ultrasonic sensor.
    """

    def __init__(
        self,
        spline: OneOf[SPLINES] = "21T",
        reach: Num(min=8, max=60, step=1) = 20,
        height: Num(min=10, max=80, step=1) = 50,
        thickness: Num(min=1.5, max=6, step=0.5) = 2.5,
        front: Literal["plain", "hc-sr04"] = "plain",
    ):
        t, R, H = float(thickness), float(reach), float(height)
        hub = SPLINES[spline]["hub_d"]
        if R < hub / 2.0 + 3.0:
            raise ValueError(f"reach {R} does not clear the {spline} horn hub")
        if front == "hc-sr04" and H < 46.0:
            raise ValueError(
                "an HC-SR04 front plate needs height >= 46 (board is 45 mm)"
            )
        w = 22.0 if front == "hc-sr04" else max(16.0, hub + 8.0)
        x0 = -hub / 2.0 - 4.0
        rounded_box(self, (x0 + R + t) / 2.0, 0.0, R + t - x0, w, 2.0, 0.0, t)
        box(self, (R + R + t) / 2.0, 0.0, t, w, 0.0, H)
        hole_z(self, 0.0, 0.0, 2.2 if spline == "21T" else 3.2, 0.0, t)
        for k in (-1, 1):  # two horn screw holes along the arm
            hole_z(self, k * (hub / 2.0 + 3.5), 0.0, 1.4, 0.0, t)
        zc = H / 2.0
        if front == "hc-sr04":
            # transducer windows (sketched on YZ: local x -> Y, local y -> Z)
            for dz in (-13.0, 13.0):
                hole_z(self, 0.0, zc + dz, 16.6, R, R + t, plane="yz")
        self.paint(PRINTED)

        self.spline, self.reach, self.height, self.front = spline, R, H, front
        horn = self.add_anchor(make_anchor("horn", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(HornMount(spline=spline), horn)
        face = make_anchor(
            "sensor" if front == "hc-sr04" else "front",
            (R, 0.0, zc) if front == "hc-sr04" else (R + t, 0.0, zc),
            z_axis=(-1.0, 0.0, 0.0) if front == "hc-sr04" else (1.0, 0.0, 0.0),
            x_axis=(0.0, 0.0, 1.0),
        )
        self.add_anchor(face)
        if front == "hc-sr04":
            self.add_interface(SensorMount(model="HC-SR04"), face)
        else:
            self.add_interface(PlaneFace(name="front"), face)


@part(
    category="Brackets",
    name="Servo U-bracket",
    configurations={
        "MG996R U": dict(model="MG996R"),
        "SG90 U": dict(model="SG90"),
    },
)
class UBracket(Part):
    """U-bracket straddling a servo: one arm screws on the horn, the other has
    the idler pivot hole on the case back; the base carries the next stage.

    Frame: base on ``z = 0..thickness``; arms on ``x = +/-(inner/2 ..
    inner/2 + thickness)``; the pivot axis along X at ``axis_height``, clear
    of the case at any angle.

    Interfaces: ``horn`` HornMount (inner face of the +X arm, +Z toward the
    servo, +X toward the base); ``base`` PlaneFace (underside); ``base_1..4``
    M3 ScrewHoles (group ``base``).

    Args:
        model: eared servo the U is sized for.
        thickness: sheet thickness.
        width: arm and base width (0 = case width + 6).
    """

    def __init__(
        self,
        model: OneOf[SERVOS] = "MG996R",
        thickness: Num(min=1.5, max=5, step=0.5) = 2.5,
        width: Num(min=0, max=50, step=1) = 0,
    ):
        if model not in SERVOS:
            raise KeyError(f"UBracket needs an eared servo; got {model!r}")
        spec = SERVOS[model]
        t = float(thickness)
        w = float(width) or spec["body_w"] + 6.0
        inner = horn_face_height(spec) + 1.5
        dx = spec["shaft_dx"]
        swing = math.hypot(spec["ear_span"] / 2.0 + dx, spec["body_w"] / 2.0)
        zh = t + swing + 1.5
        H = zh + w / 2.0
        xa = inner / 2.0
        rounded_box(self, 0.0, 0.0, inner + 2 * t, w, 1.0, 0.0, t)
        for x0 in (xa, -xa - t):  # arms (YZ sketches extrude along +X)
            box(self, 0.0, (H - w / 2.0) / 2.0, w, H - w / 2.0, x0, x0 + t, plane="yz")
            cylinder_z(self, 0.0, zh, w, x0, x0 + t, plane="yz")
        hub = SPLINES[spec["spline"]]["hub_d"]
        hole_z(self, 0.0, zh, 3.2, xa, xa + t, plane="yz")  # horn screw
        hole_z(self, 0.0, zh, hub * 0.9, -xa - t, -xa, plane="yz")  # idler pivot
        base_holes = [
            (sx * inner / 4.0, sy * w / 4.0) for sx in (-1, 1) for sy in (-1, 1)
        ]
        for x, y in base_holes:
            hole_z(self, x, y, 3.2, 0.0, t)
        self.paint(ALUMINIUM)

        self.model, self.inner, self.axis_height = model, inner, zh
        horn = self.add_anchor(
            make_anchor(
                "horn", (xa, 0.0, zh), z_axis=(-1.0, 0.0, 0.0), x_axis=(0.0, 0.0, -1.0)
            )
        )
        self.add_interface(HornMount(spline=spec["spline"]), horn)
        base = self.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="base"), base)
        for i, (x, y) in enumerate(base_holes, start=1):
            a = self.add_anchor(make_anchor(f"base_{i}", (x, y, t)))
            self.add_interface(
                ScrewHole(size="M3", depth=t, drilled=True), a, group="base"
            )
