"""Hobby gear motors and their brackets: TT (yellow 1:48) and N20 micro.

Motor frame: output shaft on +Z through the origin.

* ``TTMotor`` — gearbox 37.2 x 22.5 x 18.8 (x from -11.2 to 26, the shaft
  11.2 from the gearbox end), flattened can out to x = 52, double shaft.
  ``mount`` -> ``MotorFace(TT)`` on the +Z gearbox side at the two M3 holes'
  centre (x = 21); ``shaft`` -> ``MotorShaft(TT-D5.4)`` where a wheel hub
  seats (4 mm off the face); ``mount_1..2`` ScrewHoles (group ``mount``, on
  the -Z side: an M3 x 25 goes through the gearbox into the bracket).
* ``N20Motor`` — 12 x 10 gearbox (``z = 0..gear_l``), can below, 3 mm D
  shaft; ``mount`` -> ``MotorFace(N20)`` on the gearbox face (two M1.6
  tapped holes 9 mm apart); ``shaft`` -> ``MotorShaft(N20-D3)``.

* ``Gearmotor37D`` — Pololu 37D metal gearmotor (37 mm gearbox, 6 mm D
  shaft offset 7 mm from the gearbox axis, six M3 face holes on a 31 mm
  circle), catalogue :data:`GEARMOTORS_37D` with the datasheet torque /
  speed / current / mass per item number. ``mount`` -> ``MotorFace(37D)``
  at the gearbox centre on the face; ``shaft`` -> ``MotorShaft(37D-D6)``;
  ``mount_1..6`` M3 ScrewHoles (group ``mount``).

``MotorMountBracket`` is the L-bracket that bolts either motor to a deck.

``OutrunnerMotor`` (catalogue :data:`OUTRUNNERS`) is a multirotor brushless
outrunner (0802 ... 2807): base screw patterns, shaft and prop mount from
published sources (``[Sn]`` keys); values they don't give raise :class:`UnknownMotorValue`.
"""

from __future__ import annotations

import math
from typing import ClassVar, Dict, Literal, Optional

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole, Shaft
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import box, cylinder_z, d_profile_points, hole_z, polygon_z, rounded_box
from .interfaces import MotorFace, MotorMount, MotorShaft

__all__ = [
    "GEARMOTORS_37D",
    "Gearmotor37D",
    "MOTORS",
    "MotorMountBracket",
    "N20Motor",
    "N20_RATIOS",
    "OUTRUNNERS",
    "OutrunnerMotor",
    "TTMotor",
    "UnknownMotorValue",
    "outrunner_spec",
    "pattern_holes",
]

YELLOW = "#f5c518"
CAN = "#b9bdc4"
PRINTED = "#f2a01e"

# Mount geometry the bracket needs, per motor model.
MOTORS: Dict[str, Dict] = {
    "TT": dict(
        shaft="TT-D5.4",
        half_h=11.25,  # gearbox half height (bracket clearance)
        face_to_seat=4.0,
        holes=((0.0, -8.75), (0.0, 8.75)),
        hole_d=3.2,
        shaft_x=-21.0,  # shaft position from the hole-pattern centre
        clear_d=7.0,
        span=(-27.0, 5.0),
    ),
    "N20": dict(
        shaft="N20-D3",
        half_h=5.0,
        face_to_seat=2.0,
        holes=((-4.5, 0.0), (4.5, 0.0)),
        hole_d=1.8,
        shaft_x=0.0,
        clear_d=4.5,
        span=(-8.0, 8.0),
    ),
}

N20_RATIOS = ("1:30", "1:50", "1:100", "1:150", "1:298")


@part(category="Motors", name="TT gear motor")
class TTMotor(Part):
    """Yellow TT 1:48 gear motor (3-6 V), double output shaft.

    Source: common TT motor drawings (gearbox 37 x 22.5 x 18.8, 5.4 mm D
    shaft with a 3.7 mm flat, two M3 holes 17.5 mm apart).
    Estimated: can length and flats, hole position from the shaft (21 mm),
    shaft boss.

    Args:
        double_shaft: model the second output shaft on the -Z side.
    """

    def __init__(self, double_shaft: bool = True):
        hz = 9.4
        box(self, (26.0 - 11.2) / 2.0, 0.0, 37.2, 22.5, -hz, hz)
        # flattened motor can (YZ sketch: local x -> Y, local y -> Z, along +X)
        rounded_box(self, 0.0, 0.0, 20.0, 15.0, 5.0, 25.99, 52.0, plane="yz")
        cylinder_z(self, 0.0, 0.0, 5.0, 51.99, 54.0, plane="yz")
        for x, y in ((21.0, -8.75), (21.0, 8.75)):
            hole_z(self, x, y, 3.2, -hz, hz)
        for sign in (1.0, -1.0) if double_shaft else (1.0,):
            z0, z1 = (hz, hz + 1.0) if sign > 0 else (-hz - 1.0, -hz)
            cylinder_z(self, 0.0, 0.0, 7.0, z0 - 0.01 * sign, z1)
            s0, s1 = (hz + 1.0, hz + 8.6) if sign > 0 else (-hz - 8.6, -hz - 1.0)
            # 5.4 mm D shaft, 3.7 mm across the flat
            polygon_z(self, d_profile_points(0.0, 0.0, 5.4, 3.7), s0 - 0.01, s1 + 0.01)
        self.paint(YELLOW)
        self.model = "TT"
        m = self.add_anchor(make_anchor("mount", (21.0, 0.0, hz)))
        self.add_interface(MotorFace(model="TT"), m)
        s = self.add_anchor(make_anchor("shaft", (0.0, 0.0, hz + 4.0)))
        self.add_interface(MotorShaft(shaft="TT-D5.4"), s)
        if double_shaft:
            self.add_anchor(
                make_anchor("shaft_back", (0.0, 0.0, -hz - 4.0), z_down=True)
            )
        for i, (x, y) in enumerate(((21.0, -8.75), (21.0, 8.75)), start=1):
            a = self.add_anchor(make_anchor(f"mount_{i}", (x, y, -hz), z_down=True))
            self.add_interface(
                ScrewHole(size="M3", depth=2 * hz, drilled=True), a, group="mount"
            )


@part(category="Motors", name="N20 micro gear motor")
class N20Motor(Part):
    """N20 micro metal gear motor (12 x 10 mm) with a 3 mm D shaft.

    Source: N20 datasheets (12 x 10 mm, 15 mm motor, 3 mm D shaft with a
    2.5 mm flat, 2 x M1.6 face holes 9 mm apart). Estimated: gearbox length
    per ratio (9 / 10.5 mm), shaft length.

    Args:
        ratio: gearbox ratio (sets the gearbox length).
    """

    RATIOS: ClassVar[tuple] = N20_RATIOS

    def __init__(
        self, ratio: Literal["1:30", "1:50", "1:100", "1:150", "1:298"] = "1:100"
    ):
        if ratio not in self.RATIOS:
            raise ValueError(f"Unknown N20 ratio {ratio!r}; one of {self.RATIOS}")
        gear_l = 9.0 if ratio in ("1:30", "1:50") else 10.5
        box(self, 0.0, 0.0, 12.0, 10.0, 0.0, gear_l)
        rounded_box(self, 0.0, 0.0, 12.0, 10.0, 4.5, -15.0, 0.01)
        cylinder_z(self, 0.0, 0.0, 4.0, -16.5, -14.99)
        cylinder_z(self, 0.0, 0.0, 4.0, gear_l - 0.01, gear_l + 1.0)
        # 3 mm D shaft, 2.5 mm across the flat
        polygon_z(
            self, d_profile_points(0.0, 0.0, 3.0, 2.5), gear_l + 0.99, gear_l + 10.0
        )
        for x in (-4.5, 4.5):
            hole_z(self, x, 0.0, 1.6, gear_l - 2.0, gear_l)
        self.paint(CAN)
        self.model, self.ratio, self.gear_l = "N20", ratio, gear_l
        m = self.add_anchor(make_anchor("mount", (0.0, 0.0, gear_l)))
        self.add_interface(MotorFace(model="N20"), m)
        s = self.add_anchor(make_anchor("shaft", (0.0, 0.0, gear_l + 2.0)))
        self.add_interface(MotorShaft(shaft="N20-D3"), s)


# Pololu 37D metal gearmotors, 12 V, 64 CPR encoder (helical pinion).
# Source: Pololu "37D Metal Gearmotors" datasheet rev 1.2 (Jan 2020,
# https://www.pololu.com/file/0J1736/pololu-37d-metal-gearmotors-rev-1-2.pdf):
# performance table (no-load speed, stall torque / current extrapolated at
# 12 V), "weight: 190 g to 210 g" for the encoder versions, recommended load
# limits 100 kg.mm continuous / 250 kg.mm instantaneous; product page #4755
# (https://www.pololu.com/product/4755): 37 mm diameter, 73 mm long (37Dx73L),
# 6 mm D shaft 16 mm long, six M3 face holes 15.5 mm apart (regular hexagon
# -> 31 mm circle). ``length`` is the body length behind the gearbox face.
GEARMOTORS_37D: Dict[str, Dict] = {
    "4755": dict(
        ratio=102.08,
        no_load_rpm=100.0,
        stall_torque_nm=3.334,  # 340 kg.mm x 9.80665e-3
        stall_current_a=5.5,
        no_load_current_a=0.2,
        voltage=12.0,
        max_continuous_torque_nm=0.981,  # 100 kg.mm
        max_instant_torque_nm=2.452,  # 250 kg.mm
        mass_g=200.0,  # datasheet range 190-210 g (encoder versions)
        length=73.0,
    ),
}

_37D = dict(
    d=37.0,  # gearbox / overall diameter [product page]
    shaft_d=6.0,  # [product page]
    shaft_l=16.0,  # [product page]
    hole_circle=31.0,  # six M3, neighbours 15.5 apart [product page]
    # Estimated (the dimension drawing is not machine-readable): shaft offset
    # from the gearbox axis, gearbox length, can and encoder-cap diameters,
    # bushing, D flat, tapped-hole depth, hexagon clocking.
    offset=7.0,
    gear_l=26.5,
    can_d=34.5,
    cap_d=33.0,
    cap_l=11.0,
    bushing_d=12.0,
    bushing_h=5.0,
    flat=5.5,
    tap_d=2.5,  # M3 tap drill (thread is cosmetic)
    tap_depth=5.0,
)


@part(
    category="Motors",
    name="Pololu 37D metal gearmotor",
    configurations={"#4755 (102:1, 12 V, encoder)": dict(item="4755")},
)
class Gearmotor37D(Part):
    """Pololu 37D metal gearmotor with 64 CPR encoder (12 V).

    Frame: output shaft on +Z through the origin, gearbox face on ``z = 0``,
    gearbox axis at ``(0, offset)`` (+Y), body behind the face (-Z). The six
    M3 face holes sit on a 31 mm circle around the gearbox axis, two of them
    on the line through it parallel to X.

    Sources and estimated values: see :data:`GEARMOTORS_37D`. Datasheet
    figures are on the instance: ``stall_torque_nm``, ``no_load_rpm``,
    ``stall_current_a``, ``mass_g``.

    Args:
        item: Pololu item number (gear ratio from :data:`GEARMOTORS_37D`).
    """

    TABLE: ClassVar[Dict] = GEARMOTORS_37D

    def __init__(self, item: OneOf[GEARMOTORS_37D] = "4755"):
        if item not in self.TABLE:
            raise KeyError(f"Unknown 37D item {item!r}; known: {sorted(self.TABLE)}")
        spec, g = self.TABLE[item], _37D
        cy = g["offset"]
        body_l = spec["length"]
        cylinder_z(self, 0.0, cy, g["d"], -g["gear_l"], 0.0)
        cylinder_z(
            self, 0.0, cy, g["can_d"], -(body_l - g["cap_l"]), -g["gear_l"] + 0.01
        )
        cylinder_z(self, 0.0, cy, g["cap_d"], -body_l, -(body_l - g["cap_l"]) + 0.01)
        cylinder_z(self, 0.0, 0.0, g["bushing_d"], -0.01, g["bushing_h"])
        polygon_z(
            self,
            d_profile_points(0.0, 0.0, g["shaft_d"], g["flat"]),
            g["bushing_h"] - 0.01,
            g["bushing_h"] + g["shaft_l"],
        )
        holes = self.hole_positions()
        for x, y in holes:
            hole_z(self, x, y, g["tap_d"], -g["tap_depth"], 0.0)
        self.paint(CAN)
        self.model, self.item, self.ratio = "37D", item, spec["ratio"]
        self.part_number = f"POLOLU-{item}"
        for k in ("stall_torque_nm", "no_load_rpm", "stall_current_a", "mass_g"):
            setattr(self, k, spec[k])
        self.shaft_tip = g["bushing_h"] + g["shaft_l"]
        m = self.add_anchor(make_anchor("mount", (0.0, cy, 0.0)))
        self.add_interface(MotorFace(model="37D"), m)
        s = self.add_anchor(make_anchor("shaft", (0.0, 0.0, g["bushing_h"])))
        self.add_interface(MotorShaft(shaft="37D-D6"), s)
        for i, (x, y) in enumerate(holes, start=1):
            a = self.add_anchor(make_anchor(f"mount_{i}", (x, y, 0.0)))
            self.add_interface(
                ScrewHole(size="M3", depth=g["tap_depth"], thread=True),
                a,
                group="mount",
            )

    @staticmethod
    def hole_positions() -> list:
        """The six M3 face holes (x, y) in the motor frame."""
        r, cy = _37D["hole_circle"] / 2.0, _37D["offset"]
        return [
            (r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)))
            for a in range(0, 360, 60)
        ]


@part(
    category="Motors",
    name="Motor mount bracket",
    configurations={"TT bracket": dict(model="TT"), "N20 bracket": dict(model="N20")},
)
class MotorMountBracket(Part):
    """L-bracket bolting a gear motor to a deck: a base with two M3 holes and
    an upright the motor face bolts to, the shaft passing through it.

    Frame: base on ``z = 0..thickness``; upright on ``y = 0..thickness``
    (+Y = outboard, the wheel side); the motor sits on the -Y side with its
    hole pattern at ``(0, 0, axle_height)``.

    Interfaces: ``base`` PlaneFace (underside); ``base_1..2`` M3 ScrewHoles
    (group ``base``); ``motor`` MotorMount (upright inner face, +Z toward
    the motor, +X along the motor body for ``hand="left"``).

    Estimated: bracket proportions (our own printable design).

    Args:
        model: gear motor it holds (``TT`` or ``N20``).
        thickness: sheet thickness.
        hand: which way the motor body runs from the shaft (``left``: toward
            the bracket's +X; ``right`` mirrors it, for the other side of a car).
    """

    TABLE: ClassVar[Dict] = MOTORS

    def __init__(
        self,
        model: OneOf[MOTORS] = "TT",
        thickness: Num(min=2, max=6, step=0.5) = 3,
        hand: Literal["left", "right"] = "left",
    ):
        if model not in self.TABLE:
            raise KeyError(f"Unknown motor {model!r}; known: {sorted(self.TABLE)}")
        m = self.TABLE[model]
        t = float(thickness)
        h = t + m["half_h"] + 1.5
        hs = 1.0 if hand == "left" else -1.0
        x0, x1 = sorted((m["span"][0] * hs, m["span"][1] * hs))
        top = h + m["half_h"] + 2.0
        depth = 2.0 * m["half_h"] + 6.0
        # base (inboard of the upright) and upright (XZ sketch: extrudes -Y)
        box(self, (x0 + x1) / 2.0, -depth / 2.0 + t, x1 - x0, depth, 0.0, t)
        box(self, (x0 + x1) / 2.0, top / 2.0, x1 - x0, top, -t, 0.0, plane="xz")
        for hx, hy in m["holes"]:
            # motor hole (hx, hy) -> bracket (x, z) = (hx, h - hy) (motor +Y is down)
            hole_z(self, hx * hs, h - hy * hs, m["hole_d"], -t, 0.0, plane="xz")
        hole_z(self, m["shaft_x"] * hs, h, m["clear_d"], -t, 0.0, plane="xz")
        base_holes = [(x0 + 5.0, -depth + t + 5.0), (x1 - 5.0, -depth + t + 5.0)]
        for x, y in base_holes:
            hole_z(self, x, y, 3.2, 0.0, t)
        self.paint(PRINTED)
        self.model, self.axle_height, self.hand = model, h, hand
        self.shaft_x = m["shaft_x"] * hs
        base = self.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="base"), base)
        for i, (x, y) in enumerate(base_holes, start=1):
            a = self.add_anchor(make_anchor(f"base_{i}", (x, y, t)))
            self.add_interface(
                ScrewHole(size="M3", depth=t, drilled=True), a, group="base"
            )
        mount = self.add_anchor(
            make_anchor(
                "motor", (0.0, 0.0, h), z_axis=(0.0, -1.0, 0.0), x_axis=(hs, 0.0, 0.0)
            )
        )
        self.add_interface(MotorMount(model=model), mount)


# --------------------------------------------------------------------------- #
# Brushless outrunners (drones)
# --------------------------------------------------------------------------- #


class UnknownMotorValue(ValueError):
    """No public figure exists for this value of
    this motor (``unknown``): pass it yourself under the input the message
    names (``bell_d``, ``height``...)."""


#: Multirotor outrunners.
#: Name = stator diameter x height in mm (2207 = 22 x 7) [S31].
#: ``patterns``: base screw patterns, each ``(kind, size, screw, count)``:
#: ``"cross"`` = holes in opposite pairs ``size`` apart on two perpendicular
#: axes (16 x 16; T-Motor writes the same pattern as a hole circle, "Φ19"
#: [S33]); ``"circle"`` = ``count`` holes on a ``size`` circle.
#: ``shaft_d``: motor shaft; ``prop_mount_d``: what the propeller hub sits
#: on (threaded M5 section or the bare shaft); ``prop_thread``.
#: ``bell_d`` / ``height``: overall body, None where no public figure exists.
OUTRUNNERS: Dict[str, Dict] = {
    "0802": dict(
        patterns=(("circle", 6.6, "M1.4", 3),),
        shaft_d=1.0,
        prop_mount_d=1.0,
        prop_thread=None,
        bell_d=10.55,
        height=8.4,
        source="S35 (BETAFPV 0802 2026)",
    ),
    "1103": dict(
        patterns=(("circle", 6.6, "M1.4", 3),),  # other batches: M1.6 on 8.5 [S36]
        shaft_d=1.5,
        prop_mount_d=1.5,
        prop_thread=None,
        bell_d=None,
        height=None,
        source="S36 (BETAFPV 1103)",
    ),
    "1404": dict(
        patterns=(("cross", 12.0, "M2", 4), ("cross", 9.0, "M2", 4)),
        shaft_d=1.5,
        prop_mount_d=1.5,  # T-mount: props held by M2 screws, no thread [S37]
        prop_thread=None,
        bell_d=None,
        height=None,
        source="S37 (Flash Hobby 1404, 12x12), S39 (EMAX 1404, 9x9), S30",
    ),
    "2207": dict(
        patterns=(("cross", 16.0, "M3", 4), ("cross", 19.0, "M3", 4)),
        shaft_d=4.0,
        prop_mount_d=5.0,
        prop_thread="M5",
        bell_d=26.8,
        height=31.7,
        source="S31 (EMAX ECO II 2207: M3 16x16, shaft M5), S32 (T-Motor F60 Pro V: "
        "4 mm shaft, 5 mm prop mount, 26.8 x 31.7), S30 (16x19 historic)",
    ),
    "2306": dict(
        patterns=(("cross", 16.0, "M3", 4), ("cross", 19.0, "M3", 4)),
        shaft_d=None,
        prop_mount_d=None,
        prop_thread=None,
        bell_d=None,
        height=None,
        source="S30 (220X-240X class: 16x19 historic, 16x16 increasingly)",
    ),
    "2807": dict(
        patterns=(("cross", 19.0, "M3", 4),),
        shaft_d=5.0,
        prop_mount_d=5.0,
        prop_thread="M5",
        bell_d=None,
        height=None,
        source="S33 (T-Motor 2807: Φ19 4xM3, 5 mm shaft, M5 prop thread), S34",
    ),
}


#: Sizes whose body and prop mount are all sourced: the library widget's
#: choices (the others build once you pass the missing figure).
OUTRUNNERS_COMPLETE = [
    k
    for k, v in OUTRUNNERS.items()
    if None not in (v["bell_d"], v["height"], v["prop_mount_d"])
]


def outrunner_spec(size: str) -> Dict:
    """Catalogue row of an outrunner (``"2207"``); ``KeyError`` lists the known sizes."""
    if size not in OUTRUNNERS:
        raise KeyError(f"Unknown outrunner {size!r}; known: {sorted(OUTRUNNERS)}")
    return dict(OUTRUNNERS[size], size=size)


def pattern_holes(pattern) -> list:
    """(x, y) of the holes of one base pattern, +X on the first hole."""
    kind, size, _, count = pattern
    r = size / 2.0
    if kind == "cross":
        return [(r, 0.0), (0.0, r), (-r, 0.0), (0.0, -r)]
    return [
        (r * math.cos(2 * math.pi * k / count), r * math.sin(2 * math.pi * k / count))
        for k in range(count)
    ]


@part(
    category="Motors",
    name="Brushless outrunner (drone)",
    configurations={
        "2207 (5 in quad)": dict(size="2207"),
        "0802 (whoop)": dict(size="0802"),
    },
)
class OutrunnerMotor(Part):
    """Multirotor brushless outrunner from the catalogue :data:`OUTRUNNERS`.

    Frame: base on ``z = 0`` (the face that sits on the arm), axis +Z.
    Interfaces: ``mount`` (``PlaneFace``, base, -Z) on a frame motor pad;
    ``prop_shaft`` (``Shaft(d=prop_mount_d)``, on the bell top, +Z up the
    shaft) for a propeller's ``Bore``.

    Only the body diameter and overall height are sourced (where a public source has
    them); the split between bell and prop mount is drawn, not measured
    (75 % body, 25 % prop mount). Base screw holes are tapped holes, drawn
    at the screw's nominal diameter.

    Args:
        size: stator code (``"2207"``).
        bell_d: body diameter, overrides the catalogue (needed where it is unknown).
        height: overall height incl. the prop mount, idem.
    """

    def __init__(
        self,
        size: OneOf[OUTRUNNERS_COMPLETE] = "2207",
        bell_d: Optional[float] = None,
        height: Optional[float] = None,
    ):
        spec = outrunner_spec(size)
        d = bell_d if bell_d is not None else spec["bell_d"]
        h = height if height is not None else spec["height"]
        for name, v in (
            ("bell_d", d),
            ("height", h),
            ("prop_mount_d", spec["prop_mount_d"]),
        ):
            if v is None:
                raise UnknownMotorValue(
                    f"outrunner {size}: {name} has no public figure (sources: {spec['source']}); "
                    f"pass {name}=... from the motor's datasheet"
                )
        d, h = float(d), float(h)
        body_h = 0.75 * h
        cylinder_z(self, 0.0, 0.0, d, 0.0, body_h)
        cylinder_z(self, 0.0, 0.0, spec["prop_mount_d"], body_h - 0.01, h)
        for pat in spec["patterns"]:
            screw = pat[2]
            nominal = float(screw[1:])
            for x, y in pattern_holes(pat):
                hole_z(self, x, y, nominal, 0.0, min(3.0, body_h / 3))
        self.paint(CAN)
        self.size, self.spec = size, spec
        self.bell_d, self.height = d, h
        self.shaft_d, self.prop_mount_d = spec["shaft_d"], spec["prop_mount_d"]
        self.prop_thread, self.patterns = spec["prop_thread"], spec["patterns"]
        base = self.add_anchor(make_anchor("mount", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="motor_pad"), base)
        top = self.add_anchor(make_anchor("prop_shaft", (0.0, 0.0, body_h)))
        self.add_interface(Shaft(d=spec["prop_mount_d"]), top)
