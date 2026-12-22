"""Gear trains from stdlib spur gears, bearings and shafts, moved by joint
relations.

* ``RingGear`` — internal spur gear (involute tooth spaces cut by a
  pinion-type cutter outline of the same base circle).
* ``PlanetCarrier`` — carrier plate with planet pins hanging below it and a
  bearing pocket underneath (it rides a bearing on the sun shaft).
* ``GearPlate`` — housing / mounting plate with bearing pockets.
* ``PlanetaryGearbox`` — ring fixed on a housing; input shaft in a bearing
  carries the sun; the carrier (output) runs on a second bearing on the sun
  shaft; planets on the carrier pins. Every part is placed by ``connect``;
  ``GearRelation`` s couple the sun shaft, the carrier bearing and each
  planet, so ``set_input_angle`` (or the ``input_angle`` input) turns the
  whole set at the right ratios.
* ``SimpleGearTrain`` — input / optional idler / output gears on a plate,
  meshed and related.

Frames: Z up, the input axis on the origin; all joints turn about +Z.
"""

from __future__ import annotations

import math
from typing import Any, List, Literal, Tuple

from cadbuildr.foundation import (
    Axis,
    Lathe,
    Line,
    Spline3D,
    Sweep,
    Assembly,
    Circle,
    Extrusion,
    GearRelation,
    Part,
    Point,
    Polygon,
    Sketch,
    Point3D,
    StringParameter,
    Thread,
    make_anchor,
)
from cadbuildr.foundation.interfaces import (
    Bore,
    BearingSeat,
    PlaneFace,
    ScrewHole,
)
from cadbuildr.foundation.interfaces import Shaft as ShaftIface
from cadbuildr.foundation.interfaces.features import ShaftFeature
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part
from cadbuildr.stdlib.bearings.ball_bearings.deep_groove_part import DeepGrooveBearing
from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw
from cadbuildr.stdlib.power_transmission.gears.connections import mesh_phase
from cadbuildr.stdlib.power_transmission.gears.spur_gear_part import (
    PRESSURE_ANGLE_DEG,
    SpurGear,
    spur_gear_outline,
)
from cadbuildr.stdlib.power_transmission.shafts.base_part import Shaft
from cadbuildr.stdlib.common import STEEL, add_axial_anchors

from .kinematics import (
    GearTrainError,
    compound_layout_check,
    compound_ratio,
    planetary_check,
    worm_geometry,
)

__all__ = [
    "CompoundGearTrain",
    "PlanetaryCover",
    "Worm",
    "WormDrive",
    "WormWheel",
    "WormHousing",
    "GearPlate",
    "PlanetCarrier",
    "PlanetaryGearbox",
    "RingGear",
    "SimpleGearTrain",
    "internal_gear_cutter_outline",
]

BEARINGS: dict = DeepGrooveBearing.TABLE
HOUSING_COLOR = "#5b6470"
RING_COLOR = "#b08d57"
CARRIER_COLOR = "#d9822b"


def _involute(a: float) -> float:
    return math.tan(a) - a


def internal_gear_cutter_outline(
    module: float,
    teeth: int,
    backlash: float = 0.1,
    addendum: float = 1.25,
    dedendum: float = 1.0,
    pressure_angle_deg: float = PRESSURE_ANGLE_DEG,
    flank_points: int = 6,
) -> List[Tuple[float, float]]:
    """Outline of the pinion-type cutter whose cut is an internal gear's
    tooth spaces (involute flanks of the ring's base circle).

    Cutter tooth 0 is on +X, so the ring has a tooth *space* on +X. The cutter
    teeth are ``backlash`` x module *thicker* than standard (the ring teeth
    thinner); its tip (``addendum``) is the ring's root circle, its root
    (``dedendum``) the ring's tip circle (``r_pitch - module``).
    """
    pa = math.radians(pressure_angle_deg)
    rp = module * teeth / 2
    rb = rp * math.cos(pa)
    ra = rp + addendum * module
    rf = rp - dedendum * module
    half_pitch = (math.pi / 2 + backlash) * module / (2 * rp)

    def half_angle(r: float) -> float:
        return half_pitch + _involute(pa) - _involute(math.acos(rb / max(r, rb)))

    r0 = max(rf, rb)
    radii = [r0 + (ra - r0) * i / flank_points for i in range(flank_points + 1)]
    # Tip of a thick tooth may close on itself: clip at the tip.
    radii = [r for r in radii if half_angle(r) > 0.002] or radii[:1]
    pitch = 2 * math.pi / teeth
    h0 = half_angle(r0)
    pts: List[Tuple[float, float]] = []

    def polar(r: float, a: float) -> None:
        pts.append((r * math.cos(a), r * math.sin(a)))

    for k in range(teeth):
        c = k * pitch
        for j in range(2):
            polar(rf, c - pitch / 2 + (pitch / 2 - h0) * j / 2)
        if rf < rb:
            polar(rf, c - h0)
        for r in radii:
            polar(r, c - half_angle(r))
        for r in reversed(radii):
            polar(r, c + half_angle(r))
        if rf < rb:
            polar(rf, c + h0)
        polar(rf, c + h0 + (pitch / 2 - h0) / 2)
    return pts


@part(
    category="Gear Trains/Gears",
    name="Ring gear",
    standard="ISO module · involute 20° internal",
    description="Internal spur gear (ring) by module and tooth count, mating stdlib SpurGear planets; bolts face down on a housing (PlaneFace).",
    configurations={
        "m1.5 z39": dict(module=1.5, teeth=39),
        "m1 z60": dict(module=1, teeth=60),
    },
)
class RingGear(Part):
    """Internal ring gear, ``z = 0 .. face_width``, axis +Z on the origin.

    Args:
        module: tooth size (shared with the sun and planets).
        teeth: internal tooth count.
        face_width: ring height.
        rim: radial rim thickness outside the root circle.
        phase_deg: rotation of the tooth pattern (to mesh with planets).
        bolts: through holes on a bolt circle in the rim (0 = none).
        bolt_hole: bolt clearance hole diameter.
    """

    def __init__(
        self,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        teeth: Num(min=24, max=200, step=1, integer=True, unit=None) = 39,
        face_width: Num(min=2, max=40, step=0.5) = 9,
        rim: Num(min=1, max=30, step=0.5) = 5,
        phase_deg: Num(min=-180, max=180, step=0.1, unit="deg") = 0,
        bolts: Num(min=0, max=24, step=1, integer=True, unit=None) = 0,
        bolt_hole: Num(min=1, max=20, step=0.1) = 3.4,
    ):
        m, z = float(module), int(teeth)
        rp = m * z / 2
        r_out = rp + 1.25 * m + float(rim)
        fw = float(face_width)
        phase = math.radians(float(phase_deg))
        cutter = [
            (
                x * math.cos(phase) - y * math.sin(phase),
                x * math.sin(phase) + y * math.cos(phase),
            )
            for x, y in internal_gear_cutter_outline(m, z)
        ]
        self.add_operation(
            Extrusion(Circle(Point(Sketch(self.xy()), 0.0, 0.0), r_out), fw)
        )
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), cutter), fw, cut=True)
        )
        root = rp + 1.25 * m
        self.bolt_circle = (root + r_out) / 2
        if int(bolts):
            if float(bolt_hole) >= r_out - root - 1.0:
                raise GearTrainError(
                    f"ring rim ({r_out - root:g} mm) too thin for {bolt_hole:g} mm bolt holes"
                )
            _bolt_holes(self, int(bolts), self.bolt_circle, float(bolt_hole), 0.0, fw)
        self.module, self.teeth, self.pitch_radius = m, z, rp
        self.outer_radius, self.face_width = r_out, fw
        self.tip_radius = rp - m
        bottom = self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        top = self.add_anchor(make_anchor("top", (0.0, 0.0, fw)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_interface(PlaneFace(name="ring_mount"), bottom)
        self.add_interface(PlaneFace(name="cover_mount"), top)
        self.paint(RING_COLOR)


@part(
    category="Gear Trains/Housings",
    name="Gear plate",
    description="Housing / mounting plate with deep groove bearing pockets (BearingSeat) at given positions and an optional ring-gear mounting face.",
)
class GearPlate(Part):
    """Round or slotted plate with bearing pockets from the top face.

    Args:
        radius: plate radius (round plate around the origin).
        thickness: plate thickness (must exceed the bearing width).
        bearing: deep groove bearing model of the pockets.
        second_x: x of a second pocket (0 = only the centre pocket).
        third_x: x of a third pocket (0 = none).
        bolts: tapped holes on a bolt circle around the centre (0 = none).
        bolt_circle: bolt circle radius.
        tap_drill: tap drill diameter of those holes.
    """

    def __init__(
        self,
        radius: Num(min=10, max=300, step=1) = 40,
        thickness: Num(min=3, max=40, step=0.5) = 10,
        bearing: OneOf[BEARINGS] = "608",
        second_x: Num(min=0, max=600, step=0.5) = 0,
        third_x: Num(min=0, max=600, step=0.5) = 0,
        bolts: Num(min=0, max=24, step=1, integer=True, unit=None) = 0,
        bolt_circle: Num(min=5, max=300, step=0.1) = 33,
        tap_drill: Num(min=1, max=20, step=0.1) = 2.5,
    ):
        b = BEARINGS[bearing]
        t = float(thickness)
        if t < b["B"] + 1.0:
            raise GearTrainError(
                f"GearPlate thickness {t:g} must exceed the {bearing} bearing width "
                f"{b['B']:g} + 1"
            )
        xs = [0.0] + [float(x) for x in (second_x, third_x) if float(x) > 0]
        r = float(radius)
        if len(xs) == 1:
            self.add_operation(
                Extrusion(Circle(Point(Sketch(self.xy()), 0.0, 0.0), r), t)
            )
        else:
            far = max(xs)
            w = r
            pts = [(-w, -w), (far + w, -w), (far + w, w), (-w, w)]
            self.add_operation(
                Extrusion(Polygon.from_points(Sketch(self.xy()), pts), t)
            )
        self.seat_z = t - b["B"]
        for i, x in enumerate(xs):
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), x, 0.0), b["D"] / 2.0),
                    self.seat_z,
                    t,
                    cut=True,
                )
            )
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), x, 0.0), b["d"] / 2.0 + 1.0),
                    t,
                    cut=True,
                )
            )
            seat = self.add_anchor(make_anchor(f"seat_{i}", (x, 0.0, self.seat_z)))
            self.add_interface(BearingSeat(model=bearing), seat)
        if int(bolts):
            _bolt_holes(self, int(bolts), float(bolt_circle), float(tap_drill), 1.0, t)
        top = self.add_anchor(make_anchor("top", (0.0, 0.0, t)))
        self.add_interface(PlaneFace(name="ring_mount"), top)
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.thickness, self.bearing = t, bearing
        self.paint(HOUSING_COLOR)


@part(
    category="Gear Trains/Planetary",
    name="Planet carrier",
    description="Planet carrier plate with N planet pins (Shaft interfaces) hanging below it, a bearing pocket underneath and an output boss on top.",
)
class PlanetCarrier(Part):
    """Planet carrier (``z = 0 .. thickness``, pins from ``-pin_length`` to 0).

    Args:
        planets: number of planets (equally spaced).
        orbit_radius: planet pin circle radius (sun + planet pitch radii).
        pin_diameter: planet pin diameter (the planet bore).
        pin_length: pin length below the plate.
        thickness: plate thickness (must exceed the bearing width).
        bearing: bearing in the centre pocket (it rides the sun shaft).
        boss_diameter: output boss diameter.
        boss_length: output boss length.
    """

    def __init__(
        self,
        planets: Num(min=1, max=12, step=1, integer=True, unit=None) = 3,
        orbit_radius: Num(min=5, max=300, step=0.25) = 20.25,
        pin_diameter: Num(min=1, max=30, step=0.5) = 4,
        pin_length: Num(min=1, max=60, step=0.5) = 10,
        thickness: Num(min=3, max=40, step=0.5) = 9,
        bearing: OneOf[BEARINGS] = "608",
        boss_diameter: Num(min=3, max=60, step=0.5) = 12,
        boss_length: Num(min=0, max=100, step=1) = 12,
    ):
        n, a, t = int(planets), float(orbit_radius), float(thickness)
        b = BEARINGS[bearing]
        if t < b["B"] + 1.0:
            raise GearTrainError(
                f"carrier thickness {t:g} must exceed the {bearing} width {b['B']:g} + 1"
            )
        rp = float(pin_diameter) / 2.0
        r_plate = a + rp + 5.0
        self.add_operation(
            Extrusion(Circle(Point(Sketch(self.xy()), 0.0, 0.0), r_plate), t)
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), b["D"] / 2.0),
                0.0,
                b["B"],
                cut=True,
            )
        )
        if float(boss_length) > 0:
            self.add_operation(
                Extrusion(
                    Circle(
                        Point(Sketch(self.xy()), 0.0, 0.0), float(boss_diameter) / 2
                    ),
                    t,
                    t + float(boss_length),
                )
            )
        L = float(pin_length)
        for i in range(n):
            phi = 2 * math.pi * i / n
            x, y = a * math.cos(phi), a * math.sin(phi)
            self.add_operation(
                Extrusion(Circle(Point(Sketch(self.xy()), x, y), rp), -L, 0.0)
            )
            pin = self.add_anchor(
                make_anchor(
                    f"pin_{i}",
                    (x, y, -L),
                    z_axis=(0, 0, 1),
                    x_axis=(math.cos(phi), math.sin(phi), 0.0),
                )
            )
            self.add_interface(ShaftIface(d=float(pin_diameter)), pin)
        seat = self.add_anchor(make_anchor("seat", (0.0, 0.0, b["B"]), z_down=True))
        self.add_interface(BearingSeat(model=bearing), seat)
        self.add_anchor(make_anchor("output", (0.0, 0.0, t + float(boss_length))))
        self.planets, self.orbit_radius, self.thickness = n, a, t
        self.paint(CARRIER_COLOR)


@part(
    category="Gear Trains/Planetary",
    name="Planetary cover",
    description="Cover plate closing a planetary gearbox: output bearing pocket on top (the carrier boss passes through it) and counterbored screw holes (ScrewHole) on a bolt circle.",
)
class PlanetaryCover(Part):
    """Cover plate (``z = 0 .. thickness``, axis on the origin).

    Args:
        radius: plate radius (the ring's outer radius).
        bearing: output bearing in the top pocket.
        bolts: screw holes on the bolt circle.
        bolt_circle: bolt circle radius.
        screw: screw size of the holes.
    """

    def __init__(
        self,
        radius: Num(min=10, max=300, step=0.5) = 37,
        bearing: OneOf[BEARINGS] = "6801",
        bolts: Num(min=3, max=24, step=1, integer=True, unit=None) = 6,
        bolt_circle: Num(min=5, max=300, step=0.1) = 33,
        screw: Literal["M3"] = "M3",
    ):
        b = BEARINGS[bearing]
        t = b["B"] + 2.0
        r = float(radius)
        if float(bolt_circle) + 3.5 > r:
            raise GearTrainError("cover bolt circle too close to its rim")
        self.add_operation(Extrusion(Circle(Point(Sketch(self.xy()), 0.0, 0.0), r), t))
        self.seat_z = t - b["B"]
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), b["D"] / 2.0),
                self.seat_z,
                t,
                cut=True,
            )
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), b["d"] / 2.0 + 1.0),
                t,
                cut=True,
            )
        )
        _bolt_holes(self, int(bolts), float(bolt_circle), 3.4, 0.0, t)
        bottom = self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="cover"), bottom)
        seat = self.add_anchor(make_anchor("seat", (0.0, 0.0, self.seat_z)))
        self.add_interface(BearingSeat(model=bearing), seat)
        for i in range(int(bolts)):
            a = 2 * math.pi * i / int(bolts)
            x, y = float(bolt_circle) * math.cos(a), float(bolt_circle) * math.sin(a)
            hole = self.add_anchor(make_anchor(f"bolt_{i}", (x, y, t)))
            self.add_interface(
                ScrewHole(size=screw, depth=t, thread=False, drilled=True), hole
            )
        self.add_anchor(make_anchor("top", (0.0, 0.0, t)))
        self.thickness, self.bolt_circle = t, float(bolt_circle)
        self.paint(HOUSING_COLOR)


def _bolt_holes(
    part_: Part, n: int, radius: float, d: float, z0: float, z1: float
) -> None:
    """Cut ``n`` holes of diameter ``d`` on a bolt circle (first on +X)."""
    for i in range(int(n)):
        a = 2 * math.pi * i / int(n)
        part_.add_operation(
            Extrusion(
                Circle(
                    Point(
                        Sketch(part_.xy()), radius * math.cos(a), radius * math.sin(a)
                    ),
                    d / 2.0,
                ),
                z0,
                z1,
                cut=True,
            )
        )


def _name(component: Any, name: str) -> Any:
    component.name = StringParameter(value=name)
    return component


@assembly(
    category="Gear Trains/Planetary",
    name="Planetary gearbox",
    description="Simple planetary reduction from stdlib spur gears, deep groove bearings and a shaft: ring fixed, sun in, carrier out. Tooth counts are checked (concentric, equal spacing, planet clearance); every part is connected and GearRelations turn the set from the input angle.",
    configurations={
        "3.6:1 (15/12/39, 3 planets)": dict(sun=15, planet=12, planets=3),
        "4:1 (16/16/48, 4 planets)": dict(sun=16, planet=16, planets=4),
        "5:1 (12/18/48, 3 planets)": dict(sun=12, planet=18, planets=3),
    },
)
class PlanetaryGearbox(Assembly):
    """Planetary gearbox (ring fixed, sun input, carrier output).

    ``ratio`` = 1 + ring / sun; ``check`` = the :class:`PlanetaryCheck`;
    ``set_input_angle(deg)`` turns the input shaft (the relations move the
    carrier and planets).

    Args:
        input_angle: sun / input shaft rotation, degrees.
        sun: sun tooth count.
        planet: planet tooth count (ring = sun + 2 planet).
        planets: number of planets.
        module: gear module.
        face_width: gear face width.
        bearing: deep groove bearing of the input and carrier supports (shaft = its bore).
        cover: close the box: taller ring, cover plate with an output
            bearing on the carrier boss, DIN 912 screws on a bolt circle
            (one connected, the rest by a polar component pattern).
        bolts: number of cover screws.
    """

    def __init__(
        self,
        input_angle: Num(min=-1440, max=1440, step=1, unit="deg") = 0,
        sun: Num(min=8, max=80, step=1, integer=True, unit=None) = 15,
        planet: Num(min=8, max=80, step=1, integer=True, unit=None) = 12,
        planets: Num(min=1, max=8, step=1, integer=True, unit=None) = 3,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        face_width: Num(min=2, max=30, step=0.5) = 8,
        bearing: OneOf[BEARINGS] = "608",
        cover: bool = False,
        bolts: Num(min=3, max=12, step=1, integer=True, unit=None) = 6,
    ):
        zs, zp, n, m = int(sun), int(planet), int(planets), float(module)
        chk = planetary_check(zs, zp, n)
        if not chk.ok:
            raise GearTrainError(
                "planetary set does not work: " + "; ".join(chk.problems)
            )
        zr = chk.ring
        b = BEARINGS[bearing]
        d = b["d"]
        fw = float(face_width)
        if m * zs / 2 - 1.25 * m <= d / 2 + 0.5:
            raise GearTrainError(
                f"sun ({zs} teeth, module {m:g}) is too small for a {d:g} mm "
                "shaft: raise the sun teeth / module or pick a smaller bearing"
            )
        orbit = m * (zs + zp) / 2
        pin_d = max(2.0, min(8.0, round(m * zp / 2 - 1.25 * m - 2.0)))
        gap = 0.5
        housing_t = b["B"] + 3.0
        rim = 7.0 if cover else 5.0
        ring_r = m * zr / 2 + 1.25 * m + rim
        base = 0.0 if zp % 2 else math.pi / zp
        ring_phase = base * zp / zr

        carrier_t = b["B"] + 2.0
        out_model = "6801"  # 12 mm bore = the carrier boss
        out_b = BEARINGS[out_model]
        cover_t = out_b["B"] + 2.0
        ring_h = fw + 2 * gap + ((carrier_t + gap) if cover else 0.0)
        bolt_circle = m * zr / 2 + 1.25 * m + rim / 2
        housing = _name(
            GearPlate(
                radius=ring_r + 6.0,
                thickness=housing_t,
                bearing=bearing,
                bolts=int(bolts) if cover else 0,
                bolt_circle=bolt_circle,
            ),
            "housing",
        )
        ring = _name(
            RingGear(
                module=m,
                teeth=zr,
                face_width=ring_h,
                rim=rim,
                phase_deg=math.degrees(ring_phase),
                bolts=int(bolts) if cover else 0,
            ),
            "ring_gear",
        )
        bearing_in = _name(DeepGrooveBearing(model=bearing), "bearing_input")
        bearing_carrier = _name(DeepGrooveBearing(model=bearing), "bearing_carrier")
        z_gear = housing_t + gap  # gear bottoms
        z_carrier = z_gear + fw + gap  # carrier bottom (= ring top)
        shaft_start = -6.0  # input stub below the housing
        shaft_len = (z_carrier + b["B"] - 0.5) - shaft_start
        shaft = _name(Shaft(diameter=d, length=shaft_len), "input_shaft")
        sun_gear = _name(SpurGear(module=m, teeth=zs, face_width=fw, bore=d), "sun")
        carrier = _name(
            PlanetCarrier(
                planets=n,
                orbit_radius=orbit,
                pin_diameter=pin_d,
                pin_length=fw + 2 * gap,
                thickness=carrier_t,
                bearing=bearing,
                boss_diameter=out_b["d"],
                boss_length=(gap + cover_t + 3.0) if cover else 12.0,
            ),
            "carrier",
        )

        self.ground(housing)
        self.connect(ring.interface("bottom"), housing.interface("top"))
        self.connect(bearing_in.interface("bottom"), housing.interface("seat_0"))
        seat_z = housing.seat_z
        theta = math.radians(float(input_angle))
        self.input_joint = self.connect(
            shaft.interface("axis"),
            bearing_in.interface("axis"),
            offset=shaft_start - seat_z,
            angle=0.0,
        ).joint
        self.connect(
            sun_gear.interface("axis"),
            shaft.interface("axis"),
            offset=z_gear - shaft_start,
        )
        self.carrier_bearing_joint = self.connect(
            bearing_carrier.interface("axis"),
            shaft.interface("axis"),
            offset=z_carrier - shaft_start,
        ).joint
        self.connect(carrier.interface("seat"), bearing_carrier.interface("top"))
        self.planet_joints = []
        self.planet_gears = []
        for i in range(n):
            phi = 2 * math.pi * i / n
            planet_gear = _name(
                SpurGear(module=m, teeth=zp, face_width=fw, bore=pin_d), f"planet_{i}"
            )
            phase = base + phi * zs / zp
            joint = self.connect(
                planet_gear.interface("axis"),
                carrier.interface(f"pin_{i}"),
                offset=gap,
                angle=phase,
            ).joint
            self.planet_joints.append((joint, phase))
            self.planet_gears.append(planet_gear)
        # Relations: carrier = sun * zs / (zs + zr) (ring fixed); in the
        # carrier frame each planet turns zs / zp against the sun.
        self.add_relation(
            GearRelation(
                driver=self.input_joint,
                driven=self.carrier_bearing_joint,
                ratio=zr / (zs + zr),
                reverse=True,
            )
        )
        for joint, phase in self.planet_joints:
            self.add_relation(
                GearRelation(
                    driver=self.carrier_bearing_joint,
                    driven=joint,
                    ratio=zs / zp,
                    offset=phase,
                )
            )
        self.cover = None
        self.screws: List[Any] = []
        if cover:
            lid = _name(
                PlanetaryCover(
                    radius=ring_r,
                    bearing=out_model,
                    bolts=int(bolts),
                    bolt_circle=bolt_circle,
                ),
                "cover",
            )
            self.connect(lid.interface("bottom"), ring.interface("top"))
            out_bearing = _name(DeepGrooveBearing(model=out_model), "bearing_output")
            self.connect(out_bearing.interface("bottom"), lid.interface("seat"))
            grip = lid.thickness + ring_h
            screw = _name(
                DIN912Screw(size="M3", length=math.ceil(grip + 6.0), with_thread=False),
                "cover_screw",
            )
            self.connect(screw.interface("head_seat"), lid.interface("bolt_0"))
            self.screws = self.polar_pattern(screw, int(bolts))
            self.cover = lid
        self.input_joint.set_angle(theta)
        self.check_result = chk
        self.ratio = chk.ratio
        self.teeth = {"sun": zs, "planet": zp, "ring": zr}
        self.module = m
        self.ring_gear, self.sun_gear, self.carrier = ring, sun_gear, carrier
        self.input_angle = float(input_angle)

    @property
    def carrier_angle_deg(self) -> float:
        """Absolute carrier (output) rotation."""
        return math.degrees(
            self.input_joint.angle.value + self.carrier_bearing_joint.angle.value
        )

    def set_input_angle(self, deg: float) -> None:
        """Turn the input shaft; the relations move carrier and planets."""
        self.input_joint.set_angle(math.radians(float(deg)))
        self.input_angle = float(deg)

    set_pose = set_input_angle


@assembly(
    category="Gear Trains",
    name="Simple gear train",
    description="Input, optional idler and output stdlib spur gears on shafts in deep groove bearings on one plate; meshed at the pitch-radius centre distances and coupled by GearRelations (the idler reverses nothing but the direction).",
    configurations={
        "3:1 pair": dict(z_input=12, z_idler=0, z_output=36),
        "With idler": dict(z_input=15, z_idler=20, z_output=30),
    },
)
class SimpleGearTrain(Assembly):
    """Simple gear train on a plate (axes on +X).

    Args:
        input_angle: input shaft rotation, degrees.
        z_input: input gear teeth.
        z_idler: idler gear teeth (0 = no idler).
        z_output: output gear teeth.
        module: gear module.
        face_width: gear face width.
        bearing: bearing of every shaft (shaft diameter = bore).
    """

    def __init__(
        self,
        input_angle: Num(min=-1440, max=1440, step=1, unit="deg") = 0,
        z_input: Num(min=8, max=100, step=1, integer=True, unit=None) = 12,
        z_idler: Num(min=0, max=100, step=1, integer=True, unit=None) = 0,
        z_output: Num(min=8, max=150, step=1, integer=True, unit=None) = 36,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        face_width: Num(min=2, max=30, step=0.5) = 6,
        bearing: OneOf[BEARINGS] = "608",
    ):
        m, fw = float(module), float(face_width)
        teeth = (
            [int(z_input)] + ([int(z_idler)] if int(z_idler) else []) + [int(z_output)]
        )
        b = BEARINGS[bearing]
        d = b["d"]
        for z in teeth:
            if m * z / 2 - 1.25 * m <= d / 2 + 0.5:
                raise GearTrainError(
                    f"a {z}-tooth gear (module {m:g}) is too small for the {d:g} mm "
                    "shaft: more teeth, a larger module or a smaller bearing"
                )
        xs = [0.0]
        for z1, z2 in zip(teeth, teeth[1:]):
            xs.append(xs[-1] + m * (z1 + z2) / 2)
        plate_t = b["B"] + 3.0
        plate = _name(
            GearPlate(
                radius=max(m * z / 2 for z in teeth) + 6.0,
                thickness=plate_t,
                bearing=bearing,
                second_x=xs[1],
                third_x=xs[2] if len(xs) > 2 else 0,
            ),
            "plate",
        )
        self.ground(plate)
        z_gear = plate_t + 0.5
        shaft_start = -4.0
        joints = []
        gears = []
        roles = ["input"] + (["idler"] if len(teeth) == 3 else []) + ["output"]
        for i, (z, role) in enumerate(zip(teeth, roles)):
            brg = _name(DeepGrooveBearing(model=bearing), f"bearing_{role}")
            shaft = _name(
                Shaft(diameter=d, length=z_gear + fw + 8.0 - shaft_start),
                f"shaft_{role}",
            )
            gear = _name(
                SpurGear(module=m, teeth=z, face_width=fw, bore=d), f"gear_{role}"
            )
            self.connect(brg.interface("bottom"), plate.interface(f"seat_{i}"))
            joint = self.connect(
                shaft.interface("axis"),
                brg.interface("axis"),
                offset=shaft_start - plate.seat_z,
            ).joint
            self.connect(
                gear.interface("axis"),
                shaft.interface("axis"),
                offset=z_gear - shaft_start,
            )
            joints.append(joint)
            gears.append(gear)
        # Each driven gear sits on its driver's +X: with the driver at angle
        # 0 (tooth 0 facing it) the stdlib mesh_phase puts a gap there;
        # rolling turns it -z1/z2 times the driver from that phase.
        for (j1, g1), (j2, g2) in zip(zip(joints, gears), list(zip(joints, gears))[1:]):
            self.add_relation(
                GearRelation(
                    driver=j1,
                    driven=j2,
                    ratio=g1.teeth / g2.teeth,
                    reverse=True,
                    offset=mesh_phase(g1, g2, 0.0),
                )
            )
        joints[0].set_angle(math.radians(float(input_angle)))
        self.input_joint, self.output_joint = joints[0], joints[-1]
        self.shaft_joints = joints
        self.ratio = teeth[-1] / teeth[0]
        self.teeth = teeth
        self.input_angle = float(input_angle)

    def set_input_angle(self, deg: float) -> None:
        self.input_joint.set_angle(math.radians(float(deg)))
        self.input_angle = float(deg)

    set_pose = set_input_angle


@assembly(
    category="Gear Trains",
    name="Compound gear train",
    description="Two-stage inline compound reduction from stdlib spur gears: the middle shaft carries the stage-1 driven gear and the stage-2 pinion on two layers; shafts in deep groove bearings on one plate; GearRelations give ratio (z2/z1)(z4/z3); gear-to-shaft clearances are checked.",
    configurations={
        "9:1 (12/36, 12/36)": dict(z1=12, z2=36, z3=12, z4=36),
        "6:1 (15/45, 20/40)": dict(z1=15, z2=45, z3=20, z4=40),
    },
)
class CompoundGearTrain(Assembly):
    """Compound gear train (axes on +X; stage 1 on the lower layer, stage 2
    on the upper one). ``ratio`` = input turns per output turn;
    ``set_input_angle(deg)``.

    Args:
        input_angle: input shaft rotation, degrees.
        z1: stage 1 pinion (input shaft).
        z2: stage 1 gear (middle shaft).
        z3: stage 2 pinion (middle shaft).
        z4: stage 2 gear (output shaft).
        module: gear module.
        face_width: gear face width.
        bearing: bearing of every shaft (shaft diameter = bore).
    """

    def __init__(
        self,
        input_angle: Num(min=-1440, max=1440, step=1, unit="deg") = 0,
        z1: Num(min=8, max=100, step=1, integer=True, unit=None) = 12,
        z2: Num(min=8, max=150, step=1, integer=True, unit=None) = 36,
        z3: Num(min=8, max=100, step=1, integer=True, unit=None) = 12,
        z4: Num(min=8, max=150, step=1, integer=True, unit=None) = 36,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        face_width: Num(min=2, max=30, step=0.5) = 6,
        bearing: OneOf[BEARINGS] = "608",
    ):
        m, fw = float(module), float(face_width)
        stages = [(int(z1), int(z2)), (int(z3), int(z4))]
        b = BEARINGS[bearing]
        d = b["d"]
        problems = compound_layout_check(m, stages, d)
        if problems:
            raise GearTrainError("compound train does not fit: " + "; ".join(problems))
        xs = [0.0, m * (stages[0][0] + stages[0][1]) / 2]
        xs.append(xs[1] + m * (stages[1][0] + stages[1][1]) / 2)
        plate_t = b["B"] + 3.0
        plate = _name(
            GearPlate(
                radius=m * max(z for st in stages for z in st) / 2 + 6.0,
                thickness=plate_t,
                bearing=bearing,
                second_x=xs[1],
                third_x=xs[2],
            ),
            "plate",
        )
        self.ground(plate)
        layer = [plate_t + 0.5, plate_t + 0.5 + fw + 1.0]
        shaft_start = -4.0
        top = layer[1] + fw + 6.0
        # gears per shaft: (teeth, layer)
        per_shaft = [
            [(stages[0][0], 0)],
            [(stages[0][1], 0), (stages[1][0], 1)],
            [(stages[1][1], 1)],
        ]
        joints, gears = [], {}
        for i, shaft_gears in enumerate(per_shaft):
            brg = _name(DeepGrooveBearing(model=bearing), f"bearing_{i}")
            shaft = _name(Shaft(diameter=d, length=top - shaft_start), f"shaft_{i}")
            self.connect(brg.interface("bottom"), plate.interface(f"seat_{i}"))
            joint = self.connect(
                shaft.interface("axis"),
                brg.interface("axis"),
                offset=shaft_start - plate.seat_z,
            ).joint
            for z, lay in shaft_gears:
                gear = _name(
                    SpurGear(module=m, teeth=z, face_width=fw, bore=d), f"gear_{i}_{z}"
                )
                self.connect(
                    gear.interface("axis"),
                    shaft.interface("axis"),
                    offset=layer[lay] - shaft_start,
                )
                gears[(i, lay)] = gear
            joints.append(joint)
        for k in range(2):
            g1, g2 = gears[(k, k)], gears[(k + 1, k)]
            self.add_relation(
                GearRelation(
                    driver=joints[k],
                    driven=joints[k + 1],
                    ratio=g1.teeth / g2.teeth,
                    reverse=True,
                    offset=mesh_phase(g1, g2, 0.0),
                )
            )
        joints[0].set_angle(math.radians(float(input_angle)))
        self.input_joint, self.output_joint = joints[0], joints[-1]
        self.shaft_joints = joints
        self.ratio = compound_ratio(stages)
        self.stages = stages
        self.input_angle = float(input_angle)

    def set_input_angle(self, deg: float) -> None:
        self.input_joint.set_angle(math.radians(float(deg)))
        self.input_angle = float(deg)

    set_pose = set_input_angle


def worm_axial_points(
    module: float, overlap: float = 0.05
) -> List[Tuple[float, float]]:
    """Axial tooth section of a ZA (straight-sided axial) worm, ``(x, z)``
    with ``x`` outward from the root cylinder: 20 deg flanks, tooth
    thickness ``pi m / 2`` on the pitch line (``x = 1.25 m``), addendum
    ``m``, dedendum ``1.25 m`` (ISO 1122 / DIN 3975 proportions)."""
    m = float(module)
    tan_a = math.tan(math.radians(20.0))
    w_root = math.pi * m / 4 + 1.25 * m * tan_a
    w_tip = math.pi * m / 4 - m * tan_a
    return [
        (-overlap, -w_root),
        (2.25 * m, -w_tip),
        (2.25 * m, w_tip),
        (-overlap, w_root),
    ]


def worm_axial_profile(sketch: Sketch, module: float):
    """Closed ZA worm tooth section on ``sketch`` (the part's xz plane)."""
    pts = worm_axial_points(module)
    sketch.pencil.move_to(*pts[0])
    for p in pts[1:]:
        sketch.pencil.line_to(*p)
    return sketch.pencil.close()


@part(
    category="Gear Trains/Worm",
    name="Worm",
    description="Cylindrical worm (single or multi-start helical thread of axial module m) with plain journal ends for deep groove bearings (Shaft interfaces).",
    configurations={
        "m1.5, 1 start": dict(module=1.5, starts=1),
        "m1.5, 2 starts": dict(module=1.5, starts=2),
    },
)
class Worm(Part):
    """Worm along +Z from ``z = 0`` to ``length``; the thread is centred.

    Args:
        module: axial module (axial pitch = pi x module).
        starts: thread starts (lead = starts x axial pitch).
        pitch_diameter: worm pitch diameter.
        length: overall length (journals included).
        thread_length: threaded length.
        journal: journal diameter (the bearing bore).
        with_thread: model the helical thread (slower to render).
    """

    def __init__(
        self,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        starts: Num(min=1, max=4, step=1, integer=True, unit=None) = 1,
        pitch_diameter: Num(min=6, max=80, step=0.5) = 20,
        length: Num(min=20, max=600, step=1) = 120,
        thread_length: Num(min=5, max=300, step=1) = 30,
        journal: Num(min=3, max=40, step=0.5) = 8,
        with_thread: bool = True,
    ):
        m, z1, d1 = float(module), int(starts), float(pitch_diameter)
        L, Lt, dj = float(length), float(thread_length), float(journal)
        root_r = d1 / 2 - 1.25 * m
        if root_r <= dj / 2:
            raise GearTrainError(
                f"worm root ({2 * root_r:g} mm) must exceed its journal ({dj:g} mm)"
            )
        if Lt >= L - 4:
            raise GearTrainError("worm thread must be shorter than the worm")
        z0 = (L - Lt) / 2
        self.add_operation(
            Extrusion(Circle(Point(Sketch(self.xy()), 0.0, 0.0), dj / 2.0), L)
        )
        self.add_operation(
            Extrusion(Circle(Point(Sketch(self.xy()), 0.0, 0.0), root_r), z0, z0 + Lt)
        )
        lead = math.pi * m * z1
        if with_thread:
            for k in range(z1):
                profile = worm_axial_profile(Sketch(self.xz()), m)
                self.add_operation(
                    Thread(
                        profile=profile,
                        pitch=lead,
                        height=Lt - math.pi * m,
                        radius=root_r,
                        center=Point3D(0, 0, z0 + math.pi * m * (k + 0.5)),
                        dir=Point3D(0, 0, 1),
                    )
                )
        else:
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), 0.0, 0.0), d1 / 2), z0, z0 + Lt
                )
            )
        self.module, self.starts, self.pitch_diameter = m, z1, d1
        self.length, self.lead = L, lead
        add_axial_anchors(self, L, ends=("end_a", "end_b"))
        ShaftFeature(self, d=dj, length=L)
        self.paint(STEEL)


@part(
    category="Gear Trains/Worm",
    name="Worm wheel",
    standard="ISO 1122 / DIN 3975 (cylindrical worm gear)",
    description="Throated worm wheel: involute teeth (transverse module = worm axial module) swept helically at the worm lead angle, rim cut concave around the worm (throat radius d1/2 - m about the worm axis).",
    configurations={"z30 m1.5": dict(teeth=30, module=1.5)},
)
class WormWheel(Part):
    """Worm wheel on its axis (+Z), ``z = 0 .. face_width``; mid-plane at
    ``face_width / 2`` (the worm axis lies there, ``center_distance`` along
    +Y... any direction: the throat is a surface of revolution).

    Args:
        module: transverse module (= worm axial module).
        teeth: tooth count.
        face_width: wheel width.
        bore: shaft bore.
        worm_diameter: mating worm pitch diameter (throat and helix angle).
        starts: mating worm starts (helix angle = lead angle).
        left_hand: left-hand helix (for a left-hand worm).
    """

    def __init__(
        self,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        teeth: Num(min=10, max=120, step=1, integer=True, unit=None) = 30,
        face_width: Num(min=2, max=60, step=0.5) = 12,
        bore: Num(min=2, max=30, step=0.5) = 8,
        worm_diameter: Num(min=6, max=80, step=0.5) = 20,
        starts: Num(min=1, max=4, step=1, integer=True, unit=None) = 1,
        left_hand: bool = False,
    ):
        geo = worm_geometry(module, starts, teeth, worm_diameter)
        m, z, fw = geo.module, geo.wheel_teeth, float(face_width)
        rp = m * z / 2
        if rp - 1.25 * m <= float(bore) / 2 + 1:
            raise GearTrainError(
                f"worm wheel ({z} teeth) too small for a {bore:g} bore"
            )
        # helical teeth: twist of the transverse section over the face width
        twist = math.degrees(fw * math.tan(geo.lead_angle) / rp)
        if left_hand:
            twist = -twist
        outline = Polygon.from_points(Sketch(self.xy()), spur_gear_outline(m, z))
        path = Spline3D(points=[Point3D(0, 0, 0), Point3D(0, 0, fw)])
        self.add_operation(Sweep(profile=outline, path=path, twist=twist))
        # throat: remove a torus of radius d1/2 - m around the worm axis
        s = Sketch(self.xz())
        throat = Circle(
            Point(s, geo.center_distance, fw / 2), geo.worm_pitch_diameter / 2 - m
        )
        self.add_operation(
            Lathe(throat, Axis(Line(s.origin, Point(s, 0, 1))), cut=True)
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(bore) / 2),
                fw,
                cut=True,
            )
        )
        self.module, self.teeth, self.pitch_radius = m, z, rp
        self.face_width, self.helix_twist_deg = fw, twist
        self.throat_diameter = 2 * (
            geo.center_distance - (geo.worm_pitch_diameter / 2 - m)
        )
        add_axial_anchors(self, fw)
        self.add_anchor(make_anchor("pitch_plane", (0.0, 0.0, fw / 2)))
        self.add_interface(Bore(d=float(bore)), "axis")
        self.paint(STEEL)


@part(
    category="Gear Trains/Worm",
    name="Worm housing",
    description="Base plate holding a vertical worm-wheel shaft bearing at the origin and two pillow blocks with facing bearing pockets for a worm along X at the centre distance.",
)
class WormHousing(Part):
    """Worm housing: wheel axis +Z at the origin, worm axis along +X at
    ``y = center_distance``, ``z = axis_height``; pillow block inner faces
    at ``x = -span / 2`` and ``x = +span / 2``.

    Args:
        center_distance: worm to wheel axis distance.
        axis_height: worm axis height (= wheel mid-plane).
        span: distance between the pillow blocks' inner faces.
        wheel_radius: wheel tip radius (plate sizing).
        block: pillow block thickness along X.
        bearing: bearing model of every pocket.
    """

    def __init__(
        self,
        center_distance: Num(min=10, max=400, step=0.5) = 32.5,
        axis_height: Num(min=10, max=200, step=0.5) = 26,
        span: Num(min=20, max=600, step=1) = 70,
        wheel_radius: Num(min=5, max=300, step=0.5) = 24,
        block: Num(min=5, max=40, step=0.5) = 10,
        bearing: OneOf[BEARINGS] = "608",
    ):
        b = BEARINGS[bearing]
        a, H, S, R, K = (
            float(v) for v in (center_distance, axis_height, span, wheel_radius, block)
        )
        T = b["B"] + 3.0
        if K < b["B"] + 1:
            raise GearTrainError("pillow block must be thicker than the bearing + 1")
        x0, x1 = -S / 2 - K, S / 2 + K
        y0, y1 = -R - 8.0, a + b["D"] / 2 + 6.0
        self.add_operation(
            Extrusion(
                Polygon.from_points(
                    Sketch(self.xy()), [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                ),
                T,
            )
        )
        self.seat_z = T - b["B"]
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), b["D"] / 2),
                self.seat_z,
                T,
                cut=True,
            )
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), b["d"] / 2 + 1), T, cut=True
            )
        )
        half = b["D"] / 2 + 5.0
        top = H + half
        for xa, xb in ((x0, -S / 2), (S / 2, x1)):
            self.add_operation(
                Extrusion(
                    Polygon.from_points(
                        Sketch(self.yz()),
                        [
                            (a - half, T),
                            (a + half, T),
                            (a + half, top),
                            (a - half, top),
                        ],
                    ),
                    xa,
                    xb,
                )
            )
        for x_face, sign in ((-S / 2, -1.0), (S / 2, 1.0)):
            lo, hi = sorted((x_face, x_face + sign * b["B"]))
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.yz()), a, H), b["D"] / 2), lo, hi, cut=True
                )
            )
            lo2, hi2 = sorted((x_face, x_face + sign * K))
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.yz()), a, H), b["d"] / 2 + 1),
                    lo2,
                    hi2,
                    cut=True,
                )
            )
        seat = self.add_anchor(make_anchor("wheel_seat", (0.0, 0.0, self.seat_z)))
        self.add_interface(BearingSeat(model=bearing), seat)
        sa = self.add_anchor(
            make_anchor("worm_seat_a", (-S / 2 - b["B"], a, H), z_axis=(1, 0, 0))
        )
        sb = self.add_anchor(
            make_anchor("worm_seat_b", (S / 2 + b["B"], a, H), z_axis=(-1, 0, 0))
        )
        self.add_interface(BearingSeat(model=bearing), sa)
        self.add_interface(BearingSeat(model=bearing), sb)
        self.thickness, self.span, self.block, self.bearing_width = T, S, K, b["B"]
        self.paint(HOUSING_COLOR)


@assembly(
    category="Gear Trains/Worm",
    name="Worm drive",
    description="Worm and worm wheel (stdlib spur gear as the wheel) in a housing: worm in two deep groove bearings (the second closes a checked loop), wheel on a vertical shaft; a GearRelation turns the wheel starts/teeth per worm turn; reports lead angle, self-locking and efficiency.",
    configurations={
        "30:1 self-locking": dict(wheel_teeth=30, starts=1),
        "15:1 two-start": dict(wheel_teeth=30, starts=2),
    },
)
class WormDrive(Assembly):
    """Worm drive. ``ratio`` = worm turns per wheel turn; ``geometry``
    (:class:`WormGeometry`: ``lead_angle``, ``self_locking()``,
    ``efficiency()``); ``set_pose(deg)`` turns the worm.

    The wheel is a throated helical :class:`WormWheel` ; its teeth are not phased to the worm thread.

    Args:
        worm_angle: worm rotation, degrees.
        module: axial module (shared by worm and wheel).
        starts: worm thread starts.
        wheel_teeth: wheel tooth count.
        worm_diameter: worm pitch diameter.
        friction: worm / wheel friction coefficient (self-locking check).
        with_thread: model the worm thread.
    """

    def __init__(
        self,
        worm_angle: Num(min=-36000, max=36000, step=10, unit="deg") = 0,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        starts: Num(min=1, max=4, step=1, integer=True, unit=None) = 1,
        wheel_teeth: Num(min=10, max=120, step=1, integer=True, unit=None) = 30,
        worm_diameter: Num(min=10, max=80, step=0.5) = 20,
        friction: Num(min=0.01, max=0.3, step=0.01, unit=None) = 0.08,
        with_thread: bool = True,
    ):
        geo = worm_geometry(module, starts, wheel_teeth, worm_diameter)
        m = geo.module
        bearing = "608"
        b = BEARINGS[bearing]
        fw = round(max(6.0, 0.6 * geo.worm_pitch_diameter), 1)
        wheel_tip = geo.wheel_pitch_diameter / 2 + m
        T = b["B"] + 3.0
        H = max(T + 1.0 + fw / 2, T + 2.0 + geo.worm_pitch_diameter / 2 + m)
        span = round(2 * (geo.worm_pitch_diameter / 2 + m + 6.0) + 2 * b["B"] + 20)
        span = max(span, round(5 * math.pi * m) + 2 * b["B"] + 10)
        housing = _name(
            WormHousing(
                center_distance=geo.center_distance,
                axis_height=H,
                span=span,
                wheel_radius=wheel_tip,
                bearing=bearing,
            ),
            "housing",
        )
        stick = 15.0
        worm_len = span + 2 * housing.block + stick
        worm = _name(
            Worm(
                module=m,
                starts=geo.starts,
                pitch_diameter=geo.worm_pitch_diameter,
                length=worm_len,
                thread_length=round(5 * math.pi * m),
                journal=b["d"],
                with_thread=with_thread,
            ),
            "worm",
        )
        brg_a = _name(DeepGrooveBearing(model=bearing), "worm_bearing_a")
        brg_b = _name(DeepGrooveBearing(model=bearing), "worm_bearing_b")
        brg_w = _name(DeepGrooveBearing(model=bearing), "wheel_bearing")
        shaft_start = -4.0
        wheel_z = H - fw / 2
        wheel_shaft = _name(
            Shaft(diameter=b["d"], length=wheel_z + fw + 8.0 - shaft_start),
            "wheel_shaft",
        )
        wheel = _name(
            WormWheel(
                module=m,
                teeth=geo.wheel_teeth,
                face_width=fw,
                bore=b["d"],
                worm_diameter=geo.worm_pitch_diameter,
                starts=geo.starts,
            ),
            "worm_wheel",
        )
        self.ground(housing)
        self.connect(brg_a.interface("bottom"), housing.interface("worm_seat_a"))
        self.connect(brg_b.interface("bottom"), housing.interface("worm_seat_b"))
        # bearing a's axis starts at its seat (x = -span/2 - B); the worm's
        # thread is centred between the blocks.
        worm_x0 = -span / 2 - housing.block - stick
        self.worm_joint = self.connect(
            worm.interface("axis"),
            brg_a.interface("axis"),
            offset=worm_x0 - (-span / 2 - housing.bearing_width),
        ).joint
        self.connect(worm.interface("axis"), brg_b.interface("axis"))  # loop
        self.connect(brg_w.interface("bottom"), housing.interface("wheel_seat"))
        self.wheel_joint = self.connect(
            wheel_shaft.interface("axis"),
            brg_w.interface("axis"),
            offset=shaft_start - housing.seat_z,
        ).joint
        self.connect(
            wheel.interface("axis"),
            wheel_shaft.interface("axis"),
            offset=wheel_z - shaft_start,
        )
        self.add_relation(
            GearRelation(
                driver=self.worm_joint, driven=self.wheel_joint, ratio=1.0 / geo.ratio
            )
        )
        self.geometry = geo
        self.ratio = geo.ratio
        self.self_locking = geo.self_locking(float(friction))
        self.efficiency = geo.efficiency(float(friction))
        self.worm, self.wheel, self.housing = worm, wheel, housing
        self.set_pose(float(worm_angle))

    @property
    def wheel_angle_deg(self) -> float:
        return math.degrees(self.wheel_joint.angle.value)

    def set_pose(self, worm_angle_deg: float) -> None:
        """Turn the worm; the wheel turns ``starts / teeth`` as much."""
        self.worm_joint.set_angle(math.radians(float(worm_angle_deg)))
        self.worm_angle = float(worm_angle_deg)
