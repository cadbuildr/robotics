"""Timing belt drive: two stdlib GT2 pulleys on shafts in bearings, a closed
belt sized from its tooth count, coupled by a ``GearRelation``.

* ``TimingBelt`` — closed GT2 belt band around two pitch circles on +X
  (pulley 1 on the origin, pulley 2 at ``center_distance``), ``z = 0 ..
  width``; its ``datum`` anchor (PlaneFace) mounts it at the pulleys' belt
  plane.
* ``BeltDrive`` — the centre distance comes from the belt length
  (:func:`~cadbuildr.robotics.mechanisms.kinematics.belt_center_distance`); the
  driven pulley turns ``z1 / z2`` per driver turn, same direction.
"""

from __future__ import annotations

import math
from typing import List, Literal, Tuple

from cadbuildr.foundation import (
    Assembly,
    Extrusion,
    GearRelation,
    Part,
    Polygon,
    Sketch,
    StringParameter,
    make_anchor,
)
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part
from cadbuildr.stdlib.bearings.ball_bearings.deep_groove_part import DeepGrooveBearing
from cadbuildr.stdlib.power_transmission.pulleys.gt2_pulley_part import GT2Pulley
from cadbuildr.stdlib.power_transmission.shafts.base_part import Shaft

from .gear_trains import GearPlate
from .kinematics import (
    MechanismError,
    belt_center_distance,
    timing_pulley_pitch_diameter,
)

__all__ = [
    "BeltDrive",
    "TimingBelt",
    "gt2_belt_layout",
    "gt2_belt_outlines",
    "gt2_tooth_section",
]

BEARINGS: dict = DeepGrooveBearing.TABLE
GT2_PITCH = 2.0
BELT_COLOR = "#2b2d30"


# GT2 2 mm belt section (Gates PowerGrip GT2 2MGT): pitch 2.0, overall
# thickness 1.38, tooth height 0.75, pitch line differential (PLD) 0.254
# (the land sits 0.254 inside the pitch line). Estimated: tooth tip radius
# 0.555 and base width 1.2 (straight flanks tangent to the tip arc; the
# published flank radius R1.0 and root fillet R0.15 are not modelled).
GT2_THICKNESS = 1.38
GT2_TOOTH_HEIGHT = 0.75
GT2_PLD = 0.254
GT2_TIP_RADIUS = 0.555
GT2_BASE_HALF_WIDTH = 0.6


def gt2_tooth_section(samples: int = 8) -> List[Tuple[float, float]]:
    """One GT2 tooth as ``(u, d)``: ``u`` along the belt (centred), ``d``
    depth inward from the land (0 at the base, 0.75 at the tip)."""
    R, h, w = GT2_TIP_RADIUS, GT2_TOOTH_HEIGHT, GT2_BASE_HALF_WIDTH
    c0 = h - R  # tip arc centre depth
    D = math.hypot(w, c0)
    phi = math.atan2(-c0, w)  # centre -> base corner
    alpha = math.acos(R / D)
    cands = [
        (R * math.cos(phi + s * alpha), c0 + R * math.sin(phi + s * alpha))
        for s in (1, -1)
    ]
    tu, td = max(cands, key=lambda p: p[0])
    t0 = math.atan2(td - c0, tu)
    arc = [
        (
            R * math.cos(t0 + (math.pi - 2 * t0) * i / samples),
            c0 + R * math.sin(t0 + (math.pi - 2 * t0) * i / samples),
        )
        for i in range(samples + 1)
    ]  # from +u side over the tip to -u side
    pts = [(w, 0.0)] + arc + [(-w, 0.0)]
    return list(reversed(pts))  # increasing u


class _PitchLoop:
    """Pitch line of an open belt (pulley 1 on the origin, pulley 2 at
    ``(c, 0)``) traversed counter-clockwise from the bottom tangent point
    of pulley 2, parametrised by arc length."""

    def __init__(self, r1: float, r2: float, c: float) -> None:
        self.r1, self.r2, self.c = r1, r2, c
        self.beta = math.asin((r2 - r1) / c)
        self.span = math.sqrt(c * c - (r2 - r1) ** 2)
        self.l_arc2 = r2 * (math.pi + 2 * self.beta)
        self.l_arc1 = r1 * (math.pi - 2 * self.beta)
        self.length = self.l_arc2 + self.l_arc1 + 2 * self.span

    def at(self, s: float) -> Tuple[Tuple[float, float], Tuple[float, float]]:
        """(point, unit tangent) at arc length ``s``."""
        s = s % self.length
        b, r1, r2, c = self.beta, self.r1, self.r2, self.c
        if s < self.l_arc2:
            a = -math.pi / 2 - b + s / r2
            return (c + r2 * math.cos(a), r2 * math.sin(a)), (-math.sin(a), math.cos(a))
        s -= self.l_arc2
        n_top = (math.cos(math.pi / 2 + b), math.sin(math.pi / 2 + b))
        if s < self.span:
            p0 = (c + r2 * n_top[0], r2 * n_top[1])
            t = (
                (r1 * n_top[0] - p0[0]) / self.span,
                (r1 * n_top[1] - p0[1]) / self.span,
            )
            return (p0[0] + t[0] * s, p0[1] + t[1] * s), t
        s -= self.span
        if s < self.l_arc1:
            a = math.pi / 2 + b + s / r1
            return (r1 * math.cos(a), r1 * math.sin(a)), (-math.sin(a), math.cos(a))
        s -= self.l_arc1
        a1 = 3 * math.pi / 2 - b
        p0 = (r1 * math.cos(a1), r1 * math.sin(a1))
        a2 = -math.pi / 2 - b
        p1 = (c + r2 * math.cos(a2), r2 * math.sin(a2))
        t = ((p1[0] - p0[0]) / self.span, (p1[1] - p0[1]) / self.span)
        return (p0[0] + t[0] * s, p0[1] + t[1] * s), t

    def offset(self, s: float, d: float) -> Tuple[float, float]:
        """Point ``d`` outward (away from the pulleys) of the pitch line."""
        (x, y), (tx, ty) = self.at(s)
        return (x + d * ty, y - d * tx)


def gt2_belt_layout(
    teeth_1: int, teeth_2: int, center_distance: float, belt_teeth: int
) -> dict:
    """Pitch loop and tooth positions of a GT2 belt on two GT2 pulleys:
    a belt tooth sits in the pulley-1 groove nearest angle 180 deg; returns
    ``{"loop", "s0", "pulley2_phase"}`` where ``pulley2_phase`` (rad) turns
    pulley 2 so a groove meets a belt tooth too."""
    r1 = teeth_1 * GT2_PITCH / (2 * math.pi)
    r2 = teeth_2 * GT2_PITCH / (2 * math.pi)
    loop = _PitchLoop(r1, r2, float(center_distance))
    if abs(loop.length - GT2_PITCH * belt_teeth) > 1e-6:
        raise MechanismError(
            f"belt pitch length {GT2_PITCH * belt_teeth:g} does not match the "
            f"pulleys at centre distance {center_distance:g} ({loop.length:.4f})"
        )
    g1 = 2 * math.pi / teeth_1
    a_star = round(math.pi / g1) * g1
    s_star = loop.l_arc2 + loop.span + r1 * (a_star - (math.pi / 2 + loop.beta))
    s0 = s_star % GT2_PITCH
    a_belt = -math.pi / 2 - loop.beta + s0 / r2  # a belt tooth on pulley 2
    g2 = 2 * math.pi / teeth_2
    return {"loop": loop, "s0": s0, "pulley2_phase": a_belt % g2}


def gt2_belt_outlines(
    teeth_1: int, teeth_2: int, center_distance: float, belt_teeth: int
) -> Tuple[
    List[Tuple[float, float]],
    List[Tuple[float, float]],
    List[List[Tuple[float, float]]],
]:
    """(back, land, teeth) of a GT2 belt, counter-clockwise: the back face
    and the land loops bound the band; each tooth is a closed section that
    overlaps the band by 0.05 mm (so it unions cleanly)."""
    lay = gt2_belt_layout(teeth_1, teeth_2, center_distance, belt_teeth)
    loop, s0 = lay["loop"], lay["s0"]
    back = GT2_THICKNESS - GT2_TOOTH_HEIGHT - GT2_PLD  # outside the pitch line
    n = max(int(loop.length / 2.0), 64)
    outer = [loop.offset(loop.length * i / n, back) for i in range(n)]
    land = [loop.offset(loop.length * i / n, -GT2_PLD) for i in range(n)]
    section = gt2_tooth_section()
    teeth = []
    for k in range(int(belt_teeth)):
        sc = s0 + GT2_PITCH * k
        pts = [loop.offset(sc + u, -(GT2_PLD + d)) for u, d in section]
        # close the section 0.05 mm inside the band
        pts[-1] = loop.offset(sc + section[-1][0], -GT2_PLD + 0.05)
        pts[0] = loop.offset(sc + section[0][0], -GT2_PLD + 0.05)
        teeth.append(pts)
    return outer, land, teeth


@part(
    category="Belt Drives",
    name="Timing belt",
    standard="GT2 2 mm (Gates 2MGT)",
    description="Closed GT2 timing belt with its real tooth section (pitch 2, thickness 1.38, tooth height 0.75, PLD 0.254) wrapped on two GT2 pulleys at the exact centre distance for its tooth count.",
)
class TimingBelt(Part):
    """Closed GT2 belt (pulley 1 on the origin, pulley 2 on +X); teeth sit
    in the pulley grooves at the drive's rest pose (pulley 2 phased by
    :func:`gt2_belt_layout`).

    Args:
        teeth_1: driver pulley teeth.
        teeth_2: driven pulley teeth.
        belt_teeth: belt tooth count (pitch length = 2 x teeth).
        width: belt width (6, 9 or 12 for GT2).

    Estimated: tooth tip radius 0.555 and base width 1.2 (see module notes).
    """

    def __init__(
        self,
        teeth_1: Num(min=10, max=80, step=1, integer=True, unit=None) = 20,
        teeth_2: Num(min=10, max=80, step=1, integer=True, unit=None) = 40,
        belt_teeth: Num(min=40, max=1000, step=1, integer=True, unit=None) = 200,
        width: Literal[6, 9, 12] = 6,
    ):
        z1, z2, n = int(teeth_1), int(teeth_2), int(belt_teeth)
        d1 = timing_pulley_pitch_diameter(z1, GT2_PITCH)
        d2 = timing_pulley_pitch_diameter(z2, GT2_PITCH)
        c = belt_center_distance(GT2_PITCH * n, d1, d2)
        if c <= (d1 + d2) / 2 + 1:
            raise MechanismError("belt too short: the pulleys would overlap")
        outer, land, teeth = gt2_belt_outlines(z1, z2, c, n)
        w = float(width)
        self.add_operation(Extrusion(Polygon.from_points(Sketch(self.xy()), outer), w))
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), land), w, cut=True)
        )
        for tooth in teeth:
            self.add_operation(
                Extrusion(Polygon.from_points(Sketch(self.xy()), tooth), w)
            )
        datum = self.add_anchor(make_anchor("datum", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="belt_datum"), datum)
        self.width, self.center_distance, self.teeth = w, c, n
        self.pulley2_phase = gt2_belt_layout(z1, z2, c, n)["pulley2_phase"]
        self.paint(BELT_COLOR)


@assembly(
    category="Belt Drives",
    name="Belt drive",
    description="Two stdlib GT2 pulleys on shafts in deep groove bearings on a plate and a closed GT2 belt; the centre distance is computed from the belt tooth count, a GearRelation turns the driven pulley z1/z2 per driver turn (same direction).",
    configurations={
        "2:1 on a 200T belt": dict(teeth_1=20, teeth_2=40, belt_teeth=200),
        "1:1 on a 158T belt": dict(teeth_1=20, teeth_2=20, belt_teeth=158),
    },
)
class BeltDrive(Assembly):
    """Belt drive. ``center_distance``, ``ratio`` (driver turns per driven
    turn), ``belt_length``; ``set_pose(deg)`` turns the driver.

    Args:
        driver_angle: driver pulley rotation, degrees.
        teeth_1: driver pulley teeth.
        teeth_2: driven pulley teeth.
        belt_teeth: belt tooth count (length = 2 mm x teeth).
        bearing: shaft bearing (shaft = its bore, max 10 mm for GT2 pulleys).
    """

    def __init__(
        self,
        driver_angle: Num(min=-3600, max=3600, step=1, unit="deg") = 0,
        teeth_1: Num(min=10, max=60, step=1, integer=True, unit=None) = 20,
        teeth_2: Num(min=10, max=60, step=1, integer=True, unit=None) = 40,
        belt_teeth: Num(min=50, max=1000, step=1, integer=True, unit=None) = 200,
        bearing: OneOf[BEARINGS] = "608",
    ):
        z1, z2 = int(teeth_1), int(teeth_2)
        b = BEARINGS[bearing]
        d = b["d"]
        if d > 10:
            raise MechanismError(
                "GT2 pulleys take shafts up to 10 mm: pick a smaller bearing"
            )
        d1 = timing_pulley_pitch_diameter(z1, GT2_PITCH)
        d2 = timing_pulley_pitch_diameter(z2, GT2_PITCH)
        length = GT2_PITCH * int(belt_teeth)
        c = belt_center_distance(length, d1, d2)
        if c < (d1 + d2) / 2 + 2 * b["D"] / 2 + 4:
            raise MechanismError(
                f"belt of {int(belt_teeth)} teeth puts the pulleys {c:.1f} mm apart: "
                "too close for their bearings, use a longer belt"
            )
        plate_t = b["B"] + 3.0
        plate = GearPlate(
            radius=max(d1, d2) / 2 + 8, thickness=plate_t, bearing=bearing, second_x=c
        )
        plate.name = StringParameter(value="plate")
        self.ground(plate)
        z_pulley = plate_t + 0.5
        shaft_start = -4.0
        joints, pulleys = [], []
        for i, z in enumerate((z1, z2)):
            brg = DeepGrooveBearing(model=bearing)
            pulley = GT2Pulley(teeth=z, bore=int(d), belt_width=6)
            shaft = Shaft(diameter=d, length=z_pulley + pulley.height + 6 - shaft_start)
            for p, nm in (
                (brg, f"bearing_{i + 1}"),
                (pulley, f"pulley_{i + 1}"),
                (shaft, f"shaft_{i + 1}"),
            ):
                p.name = StringParameter(value=nm)
            self.connect(brg.interface("bottom"), plate.interface(f"seat_{i}"))
            joint = self.connect(
                shaft.interface("axis"),
                brg.interface("axis"),
                offset=shaft_start - plate.seat_z,
            ).joint
            self.connect(
                pulley.interface("axis"),
                shaft.interface("axis"),
                offset=z_pulley - shaft_start,
            )
            joints.append(joint)
            pulleys.append(pulley)
        belt = TimingBelt(teeth_1=z1, teeth_2=z2, belt_teeth=int(belt_teeth), width=6)
        belt.name = StringParameter(value="belt")
        # The belt band datum (its z = 0) on a plane at the pulleys' band.
        # Belt band centred on the pulley's belt plane (its toothed band).
        plane_z = pulleys[0].anchor("belt_plane").frame.position[2]
        band = plate.anchor("top").offset(
            [0.0, 0.0, 0.5 + plane_z - belt.width / 2], name="belt_band"
        )
        self.ground_belt(belt, band)
        self.add_relation(
            GearRelation(
                driver=joints[0],
                driven=joints[1],
                ratio=z1 / z2,
                offset=belt.pulley2_phase,
            )
        )
        self.driver_joint, self.driven_joint = joints
        self.center_distance, self.belt_length = c, length
        self.ratio = z2 / z1
        self.pulleys, self.belt = pulleys, belt
        self.set_pose(float(driver_angle))

    def ground_belt(self, belt: TimingBelt, band) -> None:
        from cadbuildr.foundation import BoolParameter, RigidJoint

        self.add_joint(
            RigidJoint(
                parent_anchor=band,
                child_anchor=belt.anchor("datum"),
                flip=BoolParameter(value=True),
            )
        )

    @property
    def driven_angle_deg(self) -> float:
        return math.degrees(self.driven_joint.angle.value)

    def set_pose(self, driver_angle_deg: float) -> None:
        """Turn the driver pulley; the driven one follows at ``z1 / z2``."""
        self.driver_joint.set_angle(math.radians(float(driver_angle_deg)))
        self.driver_angle = float(driver_angle_deg)
