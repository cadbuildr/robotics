"""Linear stages driven through joint relations: rack & pinion, lead screw.

* ``Rack`` — straight involute rack (20 deg flanks) along +X, teeth toward
  +Y, pitch line on ``y = 0``; a ``SlideShoe`` on its underside.
* ``RackPinionStage`` — base plate with a stdlib bearing + shaft + spur
  gear pinion; the rack slides under it. ``RackPinionRelation`` couples the
  pinion shaft angle to the rack offset (``travel = angle x pitch radius``).
* ``LeadScrewStage`` — base with two bearing blocks, a stdlib T8 lead screw
  in two stdlib bearings (the second bearing closes the loop: checked), a
  carriage on a slide way carrying a stdlib T8 nut (nut bore on the screw:
  loop checked); ``ScrewRelation`` couples screw angle and carriage travel.

Frames: Z up; the rack / carriage travel along +X.
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from cadbuildr.foundation import (
    Assembly,
    Circle,
    Extrusion,
    Part,
    Point,
    Polygon,
    RackPinionRelation,
    ScrewRelation,
    Sketch,
    StringParameter,
    make_anchor,
)
from cadbuildr.foundation.interfaces import BearingSeat, PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part
from cadbuildr.stdlib.bearings.ball_bearings.deep_groove_part import DeepGrooveBearing
from cadbuildr.stdlib.linear_motion.lead_screws.lead_screw_part import (
    LeadScrewNutT8,
    LeadScrewT8,
)
from cadbuildr.stdlib.power_transmission.gears.spur_gear_part import SpurGear
from cadbuildr.stdlib.power_transmission.shafts.base_part import Shaft

from .interfaces import SlideShoe, SlideWay
from .kinematics import MechanismError

__all__ = [
    "LeadScrewStage",
    "Rack",
    "RackPinionStage",
    "ScrewStageBase",
    "rack_outline",
]

BEARINGS: dict = DeepGrooveBearing.TABLE
BASE_COLOR = "#5b6470"
RACK_COLOR = "#9ea4ab"
CARRIAGE_COLOR = "#3d8bd9"


def _name(component, name: str):
    component.name = StringParameter(value=name)
    return component


def _rect(sk: Sketch, x0: float, y0: float, x1: float, y1: float):
    return Polygon.from_points(sk, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def rack_outline(
    module: float, teeth: int, body: float, backlash: float = 0.1
) -> List[Tuple[float, float]]:
    """Counter-clockwise rack outline: ``teeth`` teeth on a pitch ``p = pi m``
    with a tooth gap on ``x = 0``, pitch line ``y = 0``, body down to
    ``y = -1.25 m - body``."""
    p = math.pi * module
    tan_a = math.tan(math.radians(20.0))
    half_pitch_t = (p / 2 - backlash * module) / 2
    ha, hf = module, 1.25 * module
    x0 = -(teeth // 2) * p  # tooth k centred on x0 + (k + 1/2) p: a gap on x = 0
    x1 = x0 + teeth * p
    pts: List[Tuple[float, float]] = [(x0, -hf - body), (x1, -hf - body), (x1, -hf)]
    top: List[Tuple[float, float]] = []
    for k in range(teeth):
        c = x0 + (k + 0.5) * p
        top += [
            (c - half_pitch_t - hf * tan_a, -hf),
            (c - half_pitch_t + ha * tan_a, ha),
            (c + half_pitch_t - ha * tan_a, ha),
            (c + half_pitch_t + hf * tan_a, -hf),
        ]
    pts += list(reversed(top))
    pts.append((x0, -hf))
    return pts


@part(
    category="Stages/Rack and pinion",
    name="Rack",
    standard="ISO module · 20° straight rack",
    description="Straight involute rack along +X (teeth up +Y, pitch line y=0) with a SlideShoe underneath; mates stdlib SpurGear pinions of the same module.",
)
class Rack(Part):
    """Gear rack.

    Args:
        module: tooth size (shared with the pinion).
        teeth: number of teeth (length = teeth x pi x module).
        face_width: rack thickness along Z.
        body: rack body depth below the root line.
    """

    def __init__(
        self,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        teeth: Num(min=4, max=200, step=1, integer=True, unit=None) = 30,
        face_width: Num(min=2, max=40, step=0.5) = 8,
        body: Num(min=2, max=40, step=0.5) = 8,
    ):
        m, n, fw, h = float(module), int(teeth), float(face_width), float(body)
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), rack_outline(m, n, h)), fw)
        )
        self.module, self.teeth, self.length = m, n, n * math.pi * m
        self.face_width = fw
        shoe = self.add_anchor(
            make_anchor("shoe", (0.0, 0.0, 0.0), z_axis=(1, 0, 0), x_axis=(0, 0, 1))
        )
        self.add_interface(SlideShoe(width=fw), shoe)
        self.add_anchor(make_anchor("pitch_line", (0.0, 0.0, fw / 2)))
        self.paint(RACK_COLOR)


@part(
    category="Stages/Rack and pinion",
    name="Rack base",
    description="Base plate with a deep groove bearing pocket for the pinion shaft and a SlideWay for the rack along +X.",
)
class RackBase(Part):
    """Base of a rack & pinion stage: pinion pocket at ``(0, pinion_y)``.

    Args:
        length: plate length along X (centred).
        pinion_y: pinion axis distance from the rack pitch line.
        thickness: plate thickness (> bearing width).
        bearing: pinion bearing model.
        rack_width: rack face width (the way width).
        rack_depth: rack depth below its pitch line (plate margin).
    """

    def __init__(
        self,
        length: Num(min=40, max=1000, step=1) = 160,
        pinion_y: Num(min=5, max=200, step=0.5) = 15,
        thickness: Num(min=3, max=30, step=0.5) = 10,
        bearing: OneOf[BEARINGS] = "608",
        rack_width: Num(min=2, max=40, step=0.5) = 8,
        rack_depth: Num(min=2, max=60, step=0.5) = 12,
    ):
        b = BEARINGS[bearing]
        L, py, t = float(length), float(pinion_y), float(thickness)
        if t < b["B"] + 1:
            raise MechanismError("RackBase thickness must exceed the bearing width + 1")
        self.add_operation(
            Extrusion(
                _rect(
                    Sketch(self.xy()),
                    -L / 2,
                    -float(rack_depth) - 6,
                    L / 2,
                    py + b["D"],
                ),
                t,
            )
        )
        self.seat_z = t - b["B"]
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0, py), b["D"] / 2),
                self.seat_z,
                t,
                cut=True,
            )
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0, py), b["d"] / 2 + 1), t, cut=True
            )
        )
        seat = self.add_anchor(make_anchor("seat", (0.0, py, self.seat_z)))
        self.add_interface(BearingSeat(model=bearing), seat)
        way = self.add_anchor(
            make_anchor("way", (0.0, 0.0, t), z_axis=(1, 0, 0), x_axis=(0, 0, 1))
        )
        self.add_interface(SlideWay(width=float(rack_width)), way)
        self.thickness = t
        self.paint(BASE_COLOR)


@assembly(
    category="Stages/Rack and pinion",
    name="Rack and pinion stage",
    description="Stdlib spur gear pinion on a shaft in a deep groove bearing driving a rack along a slide way; a RackPinionRelation turns the pinion angle input into rack travel.",
    configurations={
        "m1.5 z20": dict(module=1.5, pinion_teeth=20),
        "m1 z30 long rack": dict(module=1, pinion_teeth=30, rack_teeth=60),
    },
)
class RackPinionStage(Assembly):
    """Rack & pinion stage. ``travel`` = rack offset from centre (mm);
    ``set_pose(deg)`` turns the pinion.

    Args:
        pinion_angle: pinion rotation, degrees (+ = rack toward +X).
        module: gear module.
        pinion_teeth: pinion tooth count.
        rack_teeth: rack tooth count.
        face_width: gear / rack face width.
        bearing: pinion bearing (shaft = its bore).
    """

    def __init__(
        self,
        pinion_angle: Num(min=-720, max=720, step=1, unit="deg") = 0,
        module: Num(min=0.5, max=3, step=0.5) = 1.5,
        pinion_teeth: Num(min=10, max=80, step=1, integer=True, unit=None) = 20,
        rack_teeth: Num(min=6, max=200, step=1, integer=True, unit=None) = 30,
        face_width: Num(min=2, max=30, step=0.5) = 8,
        bearing: OneOf[BEARINGS] = "608",
    ):
        m, z, fw = float(module), int(pinion_teeth), float(face_width)
        b = BEARINGS[bearing]
        rp = m * z / 2
        if rp - 1.25 * m <= b["d"] / 2 + 0.5:
            raise MechanismError(
                f"pinion ({z} teeth, module {m:g}) too small for a {b['d']:g} mm shaft"
            )
        rack_body = 6.0
        base = _name(
            RackBase(
                length=int(rack_teeth) * math.pi * m + 40,
                pinion_y=rp,
                thickness=b["B"] + 3,
                bearing=bearing,
                rack_width=fw + 1,
                rack_depth=1.25 * m + rack_body,
            ),
            "rack_base",
        )
        rack = _name(
            Rack(module=m, teeth=rack_teeth, face_width=fw + 1, body=rack_body), "rack"
        )
        brg = _name(DeepGrooveBearing(model=bearing), "pinion_bearing")
        z_gear = base.thickness + 0.5
        shaft_start = -4.0
        shaft = _name(
            Shaft(diameter=b["d"], length=z_gear + fw + 10 - shaft_start),
            "pinion_shaft",
        )
        pinion = _name(
            SpurGear(module=m, teeth=z, face_width=fw, bore=b["d"]), "pinion"
        )
        self.ground(base)
        self.rack_joint = self.connect(
            rack.interface("shoe"), base.interface("way")
        ).joint
        self.connect(brg.interface("bottom"), base.interface("seat"))
        # Pinion phase: tooth 0 straight down into the rack gap on x = 0.
        phase0 = -math.pi / 2
        self.pinion_joint = self.connect(
            shaft.interface("axis"),
            brg.interface("axis"),
            offset=shaft_start - base.seat_z,
            angle=phase0,
        ).joint
        self.connect(
            pinion.interface("axis"),
            shaft.interface("axis"),
            offset=z_gear - shaft_start,
        )
        self.add_relation(
            RackPinionRelation(
                pinion=self.pinion_joint,
                rack=self.rack_joint,
                pitch_radius=rp,
                offset=-rp * phase0,
            )
        )
        self.phase0 = phase0
        self.pitch_radius = rp
        self.set_pose(float(pinion_angle))
        self.rack, self.pinion, self.base = rack, pinion, base

    @property
    def travel(self) -> float:
        return self.rack_joint.offset.value

    def set_pose(self, pinion_angle_deg: float) -> None:
        """Turn the pinion; the rack follows (``travel = angle x r``)."""
        self.pinion_joint.set_angle(self.phase0 + math.radians(float(pinion_angle_deg)))
        self.pinion_angle = float(pinion_angle_deg)


@part(
    category="Stages/Lead screw",
    name="Screw stage base",
    description="Base plate with two end blocks holding deep groove bearings (BearingSeat, facing each other) for a lead screw along +X, and a SlideWay for the carriage.",
)
class ScrewStageBase(Part):
    """Lead screw stage base. Screw axis along +X at ``axis_height``; the end
    blocks' inner faces at ``x = 0`` and ``x = span``.

    Args:
        span: distance between the end blocks' inner faces.
        axis_height: screw axis height above the base bottom.
        width: base width (Y).
        thickness: base plate thickness.
        block: end block thickness (X, > bearing width).
        bearing: screw bearing model.
        way_width: carriage way width.
    """

    def __init__(
        self,
        span: Num(min=40, max=1000, step=1) = 200,
        axis_height: Num(min=10, max=100, step=0.5) = 22,
        width: Num(min=20, max=200, step=1) = 50,
        thickness: Num(min=3, max=30, step=0.5) = 6,
        block: Num(min=5, max=40, step=0.5) = 10,
        bearing: OneOf[BEARINGS] = "608",
        way_width: Num(min=4, max=200, step=1) = 30,
    ):
        b = BEARINGS[bearing]
        S, H, W, T, K = (float(v) for v in (span, axis_height, width, thickness, block))
        if K < b["B"] + 1:
            raise MechanismError("end block must be thicker than the bearing width + 1")
        top = H + b["D"] / 2 + 5
        self.add_operation(
            Extrusion(_rect(Sketch(self.xy()), -K, -W / 2, S + K, W / 2), T)
        )
        for x0 in (-K, S):
            self.add_operation(
                Extrusion(_rect(Sketch(self.yz()), -W / 2, T, W / 2, top), x0, x0 + K)
            )
        # Bearing pockets from the inner faces, clearance holes through.
        for x_face, sign in ((0.0, -1.0), (S, 1.0)):
            pocket_floor = x_face + sign * b["B"]
            lo, hi = sorted((x_face, pocket_floor))
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.yz()), 0.0, H), b["D"] / 2),
                    lo,
                    hi,
                    cut=True,
                )
            )
            lo2, hi2 = sorted((x_face, x_face + sign * K))
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.yz()), 0.0, H), b["d"] / 2 + 1),
                    lo2,
                    hi2,
                    cut=True,
                )
            )
        seat_a = self.add_anchor(
            make_anchor("seat_a", (-b["B"], 0.0, H), z_axis=(1, 0, 0))
        )
        seat_b = self.add_anchor(
            make_anchor("seat_b", (S + b["B"], 0.0, H), z_axis=(-1, 0, 0))
        )
        self.add_interface(BearingSeat(model=bearing), seat_a)
        self.add_interface(BearingSeat(model=bearing), seat_b)
        way = self.add_anchor(
            make_anchor("way", (0.0, 0.0, T), z_axis=(1, 0, 0), x_axis=(0, 0, 1))
        )
        self.add_interface(SlideWay(width=float(way_width)), way)
        self.span, self.axis_height, self.thickness, self.block = S, H, T, K
        self.bearing_width = b["B"]
        self.paint(BASE_COLOR)


@part(
    category="Stages/Lead screw",
    name="Screw carriage",
    description="Carriage block riding a SlideWay with a screw clearance bore along +X and a PlaneFace for a flanged lead screw nut on its -X end.",
)
class ScrewCarriage(Part):
    """Carriage: origin at its bottom centre, bore along X at ``axis_z``.

    Args:
        length: carriage length along X.
        width: carriage width (Y).
        axis_z: screw axis height above the carriage bottom.
        bore: screw clearance bore.
        way_width: way width.
    """

    def __init__(
        self,
        length: Num(min=10, max=200, step=1) = 40,
        width: Num(min=10, max=200, step=1) = 46,
        axis_z: Num(min=5, max=100, step=0.5) = 16,
        bore: Num(min=2, max=40, step=0.5) = 10.6,
        way_width: Num(min=4, max=200, step=1) = 30,
    ):
        L, W, Z = float(length), float(width), float(axis_z)
        h = Z + 12
        self.add_operation(
            Extrusion(_rect(Sketch(self.yz()), -W / 2, 0, W / 2, h), -L / 2, L / 2)
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.yz()), 0, Z), float(bore) / 2),
                -L / 2,
                L / 2,
                cut=True,
            )
        )
        shoe = self.add_anchor(
            make_anchor("shoe", (0.0, 0.0, 0.0), z_axis=(1, 0, 0), x_axis=(0, 0, 1))
        )
        self.add_interface(SlideShoe(width=float(way_width)), shoe)
        face = self.add_anchor(
            make_anchor("nut_face", (-L / 2, 0.0, Z), z_axis=(-1, 0, 0))
        )
        self.add_interface(PlaneFace(name="nut_face"), face)
        self.add_anchor(make_anchor("top", (0.0, 0.0, h)))
        self.length = L
        self.paint(CARRIAGE_COLOR)


@assembly(
    category="Stages/Lead screw",
    name="Lead screw stage",
    description="Stdlib T8 lead screw in two deep groove bearings on a base, driving a carriage with a stdlib T8 flanged nut; a ScrewRelation turns the screw angle input into carriage travel (lead per turn), the second bearing and the nut close checked loops.",
    configurations={
        "Lead from the screw": dict(lead=None),
        "Forced lead 2": dict(lead=2),
    },
)
class LeadScrewStage(Assembly):
    """Lead screw stage. ``travel`` = carriage offset (mm) from its start;
    ``set_pose(deg)`` turns the screw.

    Args:
        screw_angle: screw rotation, degrees (from the start position).
        span: distance between the bearing blocks.
        lead: travel per screw turn; empty = the screw's own lead (stdlib
            ``screw.lead``, else its pitch).
        left_hand: left-hand thread (reverses the travel).
        start: carriage start position from the left block.
        with_thread: model the screw and nut threads (stdlib T8 thread form).
    """

    def __init__(
        self,
        screw_angle: Num(min=-36000, max=36000, step=10, unit="deg") = 0,
        span: Num(min=80, max=1000, step=1) = 200,
        lead: Optional[Num(min=0.5, max=40, step=0.5)] = None,
        left_hand: bool = False,
        start: Num(min=0, max=900, step=1) = 40,
        with_thread: bool = True,
    ):
        S = float(span)
        bearing = "608"
        BEARINGS[bearing]
        carriage_len = 40.0
        if (
            float(start) < LeadScrewNutT8.FLANGE_H + 2
            or float(start) > S - carriage_len - 2
        ):
            raise MechanismError(
                f"carriage start {start:g} must lie in "
                f"{LeadScrewNutT8.FLANGE_H + 2:g}..{S - carriage_len - 2:g} mm"
            )
        H = 22.0
        base = _name(
            ScrewStageBase(span=S, axis_height=H, bearing=bearing), "stage_base"
        )
        brg_a = _name(DeepGrooveBearing(model=bearing), "bearing_a")
        brg_b = _name(DeepGrooveBearing(model=bearing), "bearing_b")
        stick = 15.0  # screw stick-out past the left block (for a coupling)
        screw_len = S + 2 * base.block + stick
        screw = _name(
            LeadScrewT8(length=screw_len, with_thread=bool(with_thread)), "lead_screw"
        )
        carriage = _name(
            ScrewCarriage(length=carriage_len, axis_z=H - base.thickness), "carriage"
        )
        nut = _name(LeadScrewNutT8(with_thread=bool(with_thread)), "nut")
        self.ground(base)
        self.connect(brg_a.interface("bottom"), base.interface("seat_a"))
        self.connect(brg_b.interface("bottom"), base.interface("seat_b"))
        # bearing a axis (+X) starts at its seat, x = -B; screw starts at
        # x = -block - stick.
        self.screw_joint = self.connect(
            screw.interface("axis"),
            brg_a.interface("axis"),
            offset=(-base.block - stick) - (-base.bearing_width),
        ).joint
        self.connect(screw.interface("axis"), brg_b.interface("axis"))  # loop
        x0 = float(start) + carriage_len / 2
        self.carriage_joint = self.connect(
            carriage.interface("shoe"), base.interface("way"), offset=x0
        ).joint
        self.connect(nut.interface("flange_seat"), carriage.interface("nut_face"))
        self.connect(nut.interface("axis"), screw.interface("axis"))  # loop: coaxial
        # Travel per turn: the screw's lead (multi-start aware), not its pitch.
        lead_mm = (
            float(lead)
            if lead is not None
            else float(getattr(screw, "lead", screw.pitch))
        )
        self.add_relation(
            ScrewRelation(
                screw=self.screw_joint,
                nut=self.carriage_joint,
                pitch=lead_mm,
                reverse=not bool(left_hand),
                offset=x0,
            )
        )
        self.start_offset = x0
        self.lead = lead_mm
        self.screw, self.carriage, self.base = screw, carriage, base
        self.set_pose(float(screw_angle))

    @property
    def travel(self) -> float:
        return self.carriage_joint.offset.value - self.start_offset

    def set_pose(self, screw_angle_deg: float) -> None:
        """Turn the screw; the carriage travels ``lead`` per turn."""
        self.screw_joint.set_angle(math.radians(float(screw_angle_deg)))
        self.screw_angle = float(screw_angle_deg)
