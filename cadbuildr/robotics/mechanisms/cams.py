"""Disc cams generated from a motion law, followers, and a cam + follower unit.

Frames (mm, Z up):

* ``DiscCam`` — cam plate on ``z = 0 .. thickness`` around its axis (+Z) at
  the origin; angle 0 of the motion program on +X, the program runs
  counter-clockwise in the cam frame. Anchors / interfaces: ``bottom``
  (``PivotBottom``), ``top`` (``PivotTop``), ``axis`` (``Bore`` for a stdlib
  shaft).
* ``CamFollowerRod`` — translating follower along its +Y; its origin is the
  follower reference point (roller centre, flat face, or knife tip) on its
  bottom face; ``shoe`` (``SlideShoe``) frame +Z along +Y.
* ``CamBase`` — plate with the cam pivot at the origin and a follower guide
  ``way`` along +Y through the cam axis (radial follower).

``CamFollower`` (assembly) turns the cam by ``cam_angle`` and puts the
follower at the pitch-curve radius the motion law gives under it.
"""

from __future__ import annotations

import math
from typing import Literal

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
from cadbuildr.foundation.interfaces import Bore
from cadbuildr.foundation.library import Num
from cadbuildr.robotics._library import assembly, part

from .interfaces import PivotBottom, PivotTop, SlideShoe, SlideWay
from .kinematics import CamError, CamProgram, cam_pitch_radius, cam_profile_points
from .links import LINK_COLORS

__all__ = ["CamBase", "CamFollower", "CamFollowerRod", "DiscCam", "cam_program"]

Law = Literal["cycloidal", "harmonic", "polynomial_345", "uniform"]
Follower = Literal["roller", "flat", "knife"]

CAM_COLOR = "#8e6fc1"
FOLLOWER_COLOR = "#c2453d"


def cam_program(
    lift: float,
    rise_deg: float = 120,
    dwell_deg: float = 60,
    return_deg: float = 120,
    law: str = "cycloidal",
) -> CamProgram:
    """Dwell-rise-dwell-return program (see :class:`CamProgram`)."""
    return CamProgram.dwell_rise_dwell_return(
        float(lift), float(rise_deg), float(dwell_deg), float(return_deg), law
    )


def _rect(sk: Sketch, x0: float, y0: float, x1: float, y1: float):
    return Polygon.from_points(sk, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


@part(
    category="Cams",
    name="Disc cam",
    description="Plate cam whose profile is generated from a dwell-rise-dwell-return motion law (cycloidal, harmonic, 3-4-5 polynomial, uniform) for a roller, flat-faced or knife-edge radial follower; fails loudly on undercut.",
    configurations={
        "Cycloidal 10 mm": dict(lift=10, law="cycloidal"),
        "Harmonic quick-return": dict(
            lift=8, rise_deg=150, dwell_deg=30, return_deg=90, law="harmonic"
        ),
        "Flat-faced follower": dict(lift=8, follower="flat", base_radius=30),
    },
)
class DiscCam(Part):
    """Disc cam generated from its motion program.

    Args:
        base_radius: base circle radius (profile at zero lift).
        lift: total follower rise.
        rise_deg: cam rotation for the rise.
        dwell_deg: dwell at full lift.
        return_deg: cam rotation for the return (the rest is the low dwell).
        law: motion law of rise and return.
        follower: follower type the profile is generated for.
        roller_radius: roller follower radius.
        thickness: cam plate thickness.
        bore: shaft bore diameter.
    """

    def __init__(
        self,
        base_radius: Num(min=5, max=200, step=1) = 25,
        lift: Num(min=0.5, max=100, step=0.5) = 10,
        rise_deg: Num(min=10, max=340, step=5, unit="deg") = 120,
        dwell_deg: Num(min=0, max=340, step=5, unit="deg") = 60,
        return_deg: Num(min=10, max=340, step=5, unit="deg") = 120,
        law: Law = "cycloidal",
        follower: Follower = "roller",
        roller_radius: Num(min=1, max=50, step=0.5) = 6,
        thickness: Num(min=1, max=40, step=0.5) = 6,
        bore: Num(min=1, max=40, step=0.5) = 8,
    ):
        self.program = cam_program(lift, rise_deg, dwell_deg, return_deg, law)
        self.base_radius, self.follower = float(base_radius), follower
        self.roller_radius = float(roller_radius) if follower == "roller" else 0.0
        if float(bore) >= 2 * float(base_radius) - 4:
            raise CamError(
                f"cam bore {bore:g} leaves no material inside base radius {base_radius:g}"
            )
        pts = cam_profile_points(
            self.program, self.base_radius, follower, self.roller_radius, samples=144
        )
        t = float(thickness)
        self.add_operation(Extrusion(Polygon.from_points(Sketch(self.xy()), pts), t))
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(bore) / 2.0),
                t,
                cut=True,
            )
        )
        self.thickness, self.bore, self.lift = t, float(bore), float(lift)
        bottom = self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        top = self.add_anchor(make_anchor("top", (0.0, 0.0, t)))
        self.add_interface(PivotBottom(d=float(bore)), bottom)
        self.add_interface(PivotTop(d=float(bore)), top)
        axis = self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_interface(Bore(d=float(bore)), axis)
        self.paint(CAM_COLOR)

    def pitch_radius(self, theta: float) -> float:
        """Follower reference distance from the axis at cam-frame angle ``theta``."""
        return cam_pitch_radius(
            self.program, self.base_radius, theta, self.follower, self.roller_radius
        )


@part(
    category="Cams",
    name="Cam follower rod",
    description="Translating radial follower (roller, flat face or knife edge) on a guided stem; slides in a CamBase guide.",
)
class CamFollowerRod(Part):
    """Translating follower: stem along +Y from its contact element.

    Args:
        follower: contact element (roller, flat face or knife edge).
        roller_radius: roller radius.
        face_width: flat face width.
        stem_width: stem width (must match the guide way width).
        length: stem length.
        thickness: follower thickness (the cam layer).
    """

    def __init__(
        self,
        follower: Follower = "roller",
        roller_radius: Num(min=1, max=50, step=0.5) = 6,
        face_width: Num(min=4, max=200, step=1) = 40,
        stem_width: Num(min=2, max=40, step=1) = 8,
        length: Num(min=10, max=400, step=1) = 70,
        thickness: Num(min=1, max=40, step=0.5) = 6,
    ):
        t, w, L = float(thickness), float(stem_width), float(length)
        sk = Sketch(self.xy())
        if follower == "roller":
            r = float(roller_radius)
            self.add_operation(
                Extrusion(Circle(Point(Sketch(self.xy()), 0.0, 0.0), r), t)
            )
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), 0.0, 0.0), r * 0.3), t, cut=True
                )
            )
            self.add_operation(Extrusion(_rect(sk, -w / 2, r + 0.5, w / 2, r + L), t))
            # Fork cheeks around the roller (visual).
            for x in (-r - 1.5, r + 0.5):
                self.add_operation(
                    Extrusion(_rect(Sketch(self.xy()), x, 0.0, x + 1.0, r + 1.0), t)
                )
        elif follower == "flat":
            fw = float(face_width)
            self.add_operation(Extrusion(_rect(sk, -fw / 2, 0.0, fw / 2, 3.0), t))
            self.add_operation(
                Extrusion(_rect(Sketch(self.xy()), -w / 2, 3.0, w / 2, L), t)
            )
        elif follower == "knife":
            tip = [(0.0, 0.0), (w / 2, w), (w / 2, L), (-w / 2, L), (-w / 2, w)]
            self.add_operation(Extrusion(Polygon.from_points(sk, tip), t))
        else:
            raise CamError(f"unknown follower {follower!r} (roller, flat or knife)")
        self.follower = follower
        self.add_anchor(make_anchor("contact", (0.0, 0.0, 0.0)))
        shoe = self.add_anchor(
            make_anchor("shoe", (0.0, 0.0, 0.0), z_axis=(0, 1, 0), x_axis=(0, 0, 1))
        )
        self.add_interface(SlideShoe(width=w), shoe)
        self.paint(FOLLOWER_COLOR)


@part(
    category="Cams",
    name="Cam base",
    description="Base plate with the cam pivot at the origin and a radial follower guide along +Y.",
)
class CamBase(Part):
    """Base plate of a cam unit.

    Args:
        size: plate half-size around the cam axis.
        height: plate thickness (z = 0 .. height).
        pin: cam pivot diameter.
        guide_y: where the follower guide blocks start (+Y).
        guide_length: guide block length along Y.
        stem_width: follower stem width (the way width).
        layer: thickness of the cam layer (guide block height).
    """

    def __init__(
        self,
        size: Num(min=20, max=400, step=1) = 60,
        height: Num(min=2, max=30, step=1) = 5,
        pin: Num(min=1, max=40, step=0.5) = 8,
        guide_y: Num(min=5, max=400, step=1) = 50,
        guide_length: Num(min=5, max=200, step=1) = 30,
        stem_width: Num(min=2, max=40, step=1) = 8,
        layer: Num(min=1, max=40, step=0.5) = 6,
    ):
        s, h, gy, gl, w = (
            float(size),
            float(height),
            float(guide_y),
            float(guide_length),
            float(stem_width),
        )
        self.add_operation(
            Extrusion(_rect(Sketch(self.xy()), -s, -s, s, gy + gl + 4), h)
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(pin) / 2.0),
                h,
                cut=True,
            )
        )
        for x0 in (-w / 2 - 8.0, w / 2 + 0.3):
            self.add_operation(
                Extrusion(
                    _rect(Sketch(self.xy()), x0, gy, x0 + 7.7, gy + gl),
                    h,
                    h + float(layer),
                )
            )
        self.height = h
        top = self.add_anchor(make_anchor("pivot_top", (0.0, 0.0, h)))
        self.add_interface(PivotTop(d=float(pin)), top)
        way = self.add_anchor(
            make_anchor("way", (0.0, 0.0, h), z_axis=(0, 1, 0), x_axis=(0, 0, 1))
        )
        self.add_interface(SlideWay(width=w), way)
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.paint(LINK_COLORS["ground"])


@assembly(
    category="Cams",
    name="Cam and follower",
    description="Disc cam on a base pivot driving a guided radial follower; the follower sits where the motion law puts it for the cam angle input.",
    configurations={
        "Roller, cycloidal": dict(follower="roller", law="cycloidal"),
        "Flat face, harmonic": dict(follower="flat", law="harmonic", base_radius=30),
        "Knife edge, 3-4-5": dict(follower="knife", law="polynomial_345"),
    },
)
class CamFollower(Assembly):
    """A cam unit: base, disc cam (revolute) and translating follower (slider).

    ``set_pose(deg)`` turns the cam and moves the follower. ``follower_lift``
    is the current lift.

    Args:
        cam_angle: cam rotation, degrees (counter-clockwise).
        base_radius: cam base circle radius.
        lift: follower rise.
        rise_deg: rise span.
        dwell_deg: top dwell span.
        return_deg: return span.
        law: motion law.
        follower: follower type.
        roller_radius: roller radius.
        thickness: cam / follower layer thickness.
    """

    def __init__(
        self,
        cam_angle: Num(min=-720, max=720, step=1, unit="deg") = 0,
        base_radius: Num(min=5, max=200, step=1) = 25,
        lift: Num(min=0.5, max=100, step=0.5) = 10,
        rise_deg: Num(min=10, max=340, step=5, unit="deg") = 120,
        dwell_deg: Num(min=0, max=340, step=5, unit="deg") = 60,
        return_deg: Num(min=10, max=340, step=5, unit="deg") = 120,
        law: Law = "cycloidal",
        follower: Follower = "roller",
        roller_radius: Num(min=1, max=50, step=0.5) = 6,
        thickness: Num(min=1, max=40, step=0.5) = 6,
    ):
        bore = 8.0
        cam = DiscCam(
            base_radius=base_radius,
            lift=lift,
            rise_deg=rise_deg,
            dwell_deg=dwell_deg,
            return_deg=return_deg,
            law=law,
            follower=follower,
            roller_radius=roller_radius,
            thickness=thickness,
            bore=bore,
        )
        reach = float(base_radius) + float(lift) + cam.roller_radius
        stem = 8.0
        rod = CamFollowerRod(
            follower=follower,
            roller_radius=roller_radius,
            face_width=max(2 * (float(base_radius) + float(lift)) * 0.9, 20.0),
            stem_width=stem,
            length=reach + 40.0,
            thickness=thickness,
        )
        base = CamBase(
            size=reach + 12.0,
            pin=bore,
            guide_y=reach + cam.roller_radius + 4.0,
            guide_length=30.0,
            stem_width=stem,
            layer=thickness,
        )
        for p, name in ((base, "cam_base"), (cam, "cam"), (rod, "follower")):
            p.name = StringParameter(value=name)
        self.ground(base)
        self.cam_joint = self.connect(
            cam.interface("bottom"),
            base.interface("pivot_top"),
            angle=math.radians(float(cam_angle)),
        ).joint
        self.follower_joint = self.connect(
            rod.interface("shoe"),
            base.interface("way"),
            offset=self._follower_offset(cam, float(cam_angle)),
        ).joint
        self.cam, self.rod, self.base = cam, rod, base
        self.cam_angle = float(cam_angle)

    @staticmethod
    def _follower_offset(cam: DiscCam, cam_angle_deg: float) -> float:
        # The follower looks along +Y: cam-frame angle 90 deg - cam angle.
        return cam.pitch_radius(math.pi / 2 - math.radians(cam_angle_deg))

    @property
    def follower_lift(self) -> float:
        return self._follower_offset(self.cam, self.cam_angle) - (
            self.cam.base_radius + self.cam.roller_radius
        )

    def set_pose(self, cam_angle_deg: float) -> None:
        """Turn the cam to ``cam_angle_deg`` and move the follower."""
        self.cam_joint.set_angle(math.radians(float(cam_angle_deg)))
        self.follower_joint.set_offset(self._follower_offset(self.cam, cam_angle_deg))
        self.cam_angle = float(cam_angle_deg)
