"""Walking robots: a 4 x 2-DoF quadruped and a 6 x 3-DoF hexapod.

Both are a printed body part with servo pockets plus one :func:`servo_leg`
/ :func:`servo_leg3` chain per leg, every joint a limited servo angle. Poses
are leg tables (``{leg: (hip, knee)}``; hexapod ``(coxa, femur, tibia)``),
gaits are keyframe lists (:mod:`.posing`), and ``rest_on_floor()`` re-grounds
the robot on its lowest toes.

Leg naming: quadruped ``front_left``, ``front_right``, ``rear_left``,
``rear_right``; hexapod ``l1 l2 l3`` (front to rear, +Y side) and ``r1 r2 r3``.
Sign convention: a positive hip (quadruped) / coxa (hexapod) angle swings the
foot forward (+X) on every leg, so one table poses both sides.
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, Literal, Tuple

from cadbuildr.foundation import Assembly, Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._geom import box, hole_z, polygon_z, rounded_box
from .brackets import CLEAR, PRINTED
from .interfaces import ServoPocket
from .kinematics import mount_servo
from .legs import ServoLink, servo_leg, servo_leg3
from .posing import (
    Gait,
    apply_leg_poses,
    creep,
    ground_on_toes,
    leg_joints,
    tripod,
    trot,
    wave,
)
from .servos import SERVOS, HobbyServo, ear_holes

__all__ = ["Hexapod", "HexapodBody", "Quadruped", "QuadrupedBody"]

QUAD_LEGS = ("front_left", "front_right", "rear_left", "rear_right")
HEX_LEGS = ("l1", "l2", "l3", "r1", "r2", "r3")


def _quad_size(spec: Dict) -> Tuple[float, float, float]:
    """(length, width, wall height) of a quadruped body for a servo."""
    wall_w = spec["body_w"] + 12.0
    length = max(90.0, 2 * wall_w + 50.0)
    width = 2 * (spec["ear_z"] + 3.0) + 24.0
    wall_h = spec["ear_span"] + 8.0
    return length, width, wall_h


@part(category="Robots/Bodies", name="Quadruped body")
class QuadrupedBody(Part):
    """Printed quadruped body: a deck with four hip walls hanging under its
    long edges, each with a pocket for a hip servo (output outward, case +X
    pointing down, so the femur hangs down at hip 0).

    Frame: deck on ``z = 0..thickness``, +X forward. Interfaces:
    ``hip_<leg>`` ServoPocket (wall outer face), ``top`` PlaneFace (deck top,
    a battery / board deck).

    Args:
        model: hip servo model (pockets, wall size and body width follow).
        thickness: deck and wall thickness.
    """

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        thickness: Num(min=2, max=6, step=0.5) = 3,
    ):
        spec = SERVOS[model]
        t = float(thickness)
        L, W, H = _quad_size(spec)
        wall_w = spec["body_w"] + 12.0
        rounded_box(self, 0.0, 0.0, L, W, 6.0, 0.0, t)
        zc = -H / 2.0 + t  # pocket (case) centre height
        self.hips: Dict[str, Tuple[float, float]] = {}
        for leg in QUAD_LEGS:
            sx = 1.0 if leg.startswith("front") else -1.0
            sy = 1.0 if leg.endswith("left") else -1.0
            x = sx * (L / 2.0 - wall_w / 2.0)
            # wall: XZ sketch extrudes along -Y; local z0..z1 -> Y = -z1..-z0
            y_out = sy * W / 2.0
            z0, z1 = (-y_out, -y_out + t) if sy > 0 else (-y_out - t, -y_out)
            box(self, x, (t - H) / 2.0 + t / 2.0, wall_w, H, z0, z1, plane="xz")
            box(
                self,
                x,
                zc,
                spec["body_w"] + 2 * CLEAR,
                spec["body_l"] + 2 * CLEAR,
                z0 - 0.01,
                z1 + 0.01,
                cut=True,
                plane="xz",
            )
            # servo +X points down (-Z), servo +Y along -X on the left wall
            # (+X on the right): a hole (hx, hy) lands at (x -/+ hy, zc - hx)
            for hx, hy in ear_holes(spec):
                hole_z(
                    self,
                    x - sy * hy,
                    zc - hx,
                    spec["ear_hole_d"] * 0.85,
                    z0,
                    z1,
                    plane="xz",
                )
            a = self.add_anchor(
                make_anchor(
                    f"hip_{leg}",
                    (x, y_out, zc),
                    z_axis=(0.0, sy, 0.0),
                    x_axis=(0.0, 0.0, -1.0),
                )
            )
            self.add_interface(ServoPocket(frame=spec["frame"]), a)
            self.hips[leg] = (x, y_out)
        self.paint(PRINTED)
        self.model, self.length, self.width, self.thickness = model, L, W, t
        top = self.add_anchor(make_anchor("top", (0.0, 0.0, t)))
        self.add_interface(PlaneFace(name="top"), top)


class _Walker(Assembly):
    """Shared posing of a legged robot (``legs``: name -> LegChain)."""

    TOE_RADIUS: ClassVar[float] = 0.0
    LEG_POSES: ClassVar[Dict[str, Dict[str, Tuple[float, ...]]]] = {}

    def set_leg_pose(self, pose: Any) -> "_Walker":
        """A named pose (``LEG_POSES``) or ``{leg: angles}``; omitted legs go to 0."""
        if isinstance(pose, str):
            if pose not in self.LEG_POSES:
                raise KeyError(
                    f"{type(self).__name__}: unknown pose {pose!r}; known: {sorted(self.LEG_POSES)}"
                )
            pose = self.LEG_POSES[pose]
        apply_leg_poses(self.legs, pose)
        return self

    def play(self, gait: Gait, frame: int) -> "_Walker":
        """Apply keyframe ``frame`` of ``gait``."""
        gait.play(self.legs, frame)
        return self

    @property
    def leg_pose(self) -> Dict[str, Tuple[float, ...]]:
        return {
            k: tuple(round(j.angle_deg, 6) for j in leg_joints(c))
            for k, c in self.legs.items()
        }

    def toes(self) -> list:
        return [c.toe for c in self.legs.values()]

    def rest_on_floor(self) -> "_Walker":
        """Re-ground on the floor plane under the lowest toes (call after a
        re-pose; the body tilts and drops so the feet touch Z = 0)."""
        ground_on_toes(self, self.body, self.toes(), toe_radius=self.TOE_RADIUS)
        return self


@assembly(
    category="Robots",
    name="Quadruped (4 x 2-DoF)",
    configurations={
        "Stand": dict(pose="stand"),
        "Sit": dict(pose="sit"),
        "Trot frame 1": dict(pose="stand", gait="trot", frame=1),
    },
)
class Quadruped(_Walker):
    """Four-legged 2-DoF walker: body, 8 servos, femur and tibia links.

    Args:
        model: servo model of every joint.
        femur_length: hip to knee axis (0 = auto from the servo).
        tibia_length: knee axis to the toe (0 = auto).
        pose: named leg pose.
        gait: play a gait keyframe instead of the pose (``none`` keeps the pose).
        frame: gait keyframe index.
        on_floor: rest on the lowest toes (else the body is held level).
    """

    LEG_POSES: ClassVar[Dict[str, Dict[str, Tuple[float, ...]]]] = {
        "straight": {},
        "stand": {leg: (-25.0, 50.0) for leg in QUAD_LEGS},
        "sit": {
            "front_left": (-10.0, 20.0),
            "front_right": (-10.0, 20.0),
            "rear_left": (-60.0, 90.0),
            "rear_right": (-60.0, 90.0),
        },
        "stretch": {
            "front_left": (40.0, 0.0),
            "front_right": (40.0, 0.0),
            "rear_left": (-40.0, 0.0),
            "rear_right": (-40.0, 0.0),
        },
    }
    GAITS: ClassVar[Dict[str, Any]] = {"trot": trot, "creep": creep}

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        femur_length: Num(min=0, max=200, step=1) = 0,
        tibia_length: Num(min=0, max=250, step=1) = 0,
        pose: Literal["straight", "stand", "sit", "stretch"] = "stand",
        gait: Literal["none", "trot", "creep"] = "none",
        frame: Num(min=0, max=11, step=1, unit=None, integer=True) = 0,
        on_floor: bool = True,
    ):
        body = QuadrupedBody(model=model)
        self.body = body
        ground_on_toes(self, body, [])
        self.legs: Dict[str, Any] = {}
        for leg in QUAD_LEGS:
            hip = HobbyServo(model=model)
            mount_servo(self, hip, body.interface(f"hip_{leg}"))
            self.legs[leg] = servo_leg(
                self,
                hip,
                ServoLink(model=model, length=femur_length, end="servo"),
                ServoLink(model=model, length=tibia_length, end="tip"),
                model=model,
                prefix=f"{leg}_",
                reverse=leg.endswith("left"),
            )
        self.set_leg_pose(pose)
        if gait != "none":
            self.play(self.GAITS[gait](), int(frame))
        if on_floor:
            self.rest_on_floor()
        self.model = model


def _hex_size(spec: Dict) -> Tuple[float, float]:
    pitch = spec["ear_span"] + 22.0
    return 2 * pitch + spec["ear_span"] + 10.0, spec["ear_span"] * 2 + 34.0


@part(category="Robots/Bodies", name="Hexapod body")
class HexapodBody(Part):
    """Hexapod deck with six coxa servo pockets (output up), three per side,
    the front and rear pairs splayed 30 deg.

    Frame: deck on ``z = 0..thickness``, +X forward. Interfaces:
    ``coxa_<leg>`` ServoPocket (deck top, case +X pointing out of the leg's
    direction); ``top`` PlaneFace.

    Args:
        model: coxa servo model.
        thickness: deck thickness.
    """

    SPLAY: ClassVar[Dict[str, float]] = {
        "l1": 60.0,
        "l2": 90.0,
        "l3": 120.0,
        "r1": -60.0,
        "r2": -90.0,
        "r3": -120.0,
    }

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        thickness: Num(min=2, max=8, step=0.5) = 4,
    ):
        spec = SERVOS[model]
        t = float(thickness)
        L, W = _hex_size(spec)
        rounded_box(self, 0.0, 0.0, L, W, 12.0, 0.0, t)
        pitch = spec["ear_span"] + 22.0
        dx = spec["shaft_dx"]
        self.coxae: Dict[str, Tuple[float, float]] = {}
        for leg, yaw in self.SPLAY.items():
            i = int(leg[1]) - 1
            x = pitch * (1 - i)
            y = (1.0 if leg[0] == "l" else -1.0) * (
                W / 2.0 - spec["ear_span"] / 2.0 - 4.0
            )
            a = math.radians(yaw)
            ux, uy = math.cos(a), math.sin(a)
            cx, cy = x - ux * dx, y - uy * dx  # case centre; the output on (x, y)
            self._pocket(spec, cx, cy, ux, uy, t)
            p = self.add_anchor(
                make_anchor(
                    f"coxa_{leg}", (cx, cy, t), z_axis=(0, 0, 1), x_axis=(ux, uy, 0.0)
                )
            )
            self.add_interface(ServoPocket(frame=spec["frame"]), p)
            self.coxae[leg] = (x, y)
        self.paint(PRINTED)
        self.model, self.length, self.width, self.thickness = model, L, W, t
        top = self.add_anchor(make_anchor("top", (0.0, 0.0, t)))
        self.add_interface(PlaneFace(name="top"), top)

    def _pocket(self, spec, cx, cy, ux, uy, t):
        hl, hw = spec["body_l"] / 2.0 + CLEAR, spec["body_w"] / 2.0 + CLEAR
        px, py = -uy, ux
        pts = [
            (cx + ux * sx * hl + px * sy * hw, cy + uy * sx * hl + py * sy * hw)
            for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))
        ]
        polygon_z(self, pts, -0.01, t + 0.01, cut=True)
        for hx, hy in ear_holes(spec):  # case frame: +X along (ux, uy)
            hole_z(
                self,
                cx + ux * hx - uy * hy,
                cy + uy * hx + ux * hy,
                spec["ear_hole_d"] * 0.85,
                0.0,
                t,
            )


@assembly(
    category="Robots",
    name="Hexapod (6 x 3-DoF)",
    configurations={
        "Stand": dict(pose="stand"),
        "Tripod frame 1": dict(pose="stand", gait="tripod", frame=1),
        "Wave frame 4": dict(pose="stand", gait="wave", frame=4),
    },
)
class Hexapod(_Walker):
    """Six-legged walker: body, 18 servos (coxa / femur / tibia per leg).

    Args:
        model: servo model of every joint.
        femur_length: femur axis to tibia axis (0 = auto).
        tibia_length: tibia axis to the toe (0 = auto).
        pose: named leg pose.
        gait: play a gait keyframe instead of the pose.
        frame: gait keyframe index.
        on_floor: rest on the lowest toes.
    """

    LEG_POSES: ClassVar[Dict[str, Dict[str, Tuple[float, ...]]]] = {
        "flat": {},
        "stand": {leg: (0.0, -20.0, 60.0) for leg in HEX_LEGS},
        "crouch": {leg: (0.0, 10.0, 85.0) for leg in HEX_LEGS},
    }
    GAITS: ClassVar[Dict[str, Any]] = {"tripod": tripod, "wave": wave}

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        femur_length: Num(min=0, max=200, step=1) = 0,
        tibia_length: Num(min=0, max=250, step=1) = 0,
        pose: Literal["flat", "stand", "crouch"] = "stand",
        gait: Literal["none", "tripod", "wave"] = "none",
        frame: Num(min=0, max=17, step=1, unit=None, integer=True) = 0,
        on_floor: bool = True,
    ):
        body = HexapodBody(model=model)
        self.body = body
        ground_on_toes(self, body, [])
        self.legs: Dict[str, Any] = {}
        for leg in HEX_LEGS:
            coxa = HobbyServo(model=model)
            mount_servo(self, coxa, body.interface(f"coxa_{leg}"))
            self.legs[leg] = servo_leg3(
                self,
                coxa,
                ServoLink(model=model, length=femur_length, end="servo"),
                ServoLink(model=model, length=tibia_length, end="tip"),
                model=model,
                prefix=f"{leg}_",
                coxa_reverse=leg.startswith("l"),
            )
        self.set_leg_pose(pose)
        if gait != "none":
            self.play(self.GAITS[gait](), int(frame))
        if on_floor:
            self.rest_on_floor()
        self.model = model
