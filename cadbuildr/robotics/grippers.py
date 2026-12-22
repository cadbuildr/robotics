"""Servo claw gripper: a palm with a fixed jaw, a jaw on the servo horn.

``ClawPalm`` frame: palm plate on ``z = 0..thickness`` with the servo pocket
(output axis on the origin, +Z); the fixed jaw is a post at the front of the
palm carrying a bar along +X on the ``-Y`` side, at the height of the horn.
``ClawJaw`` rides the horn (``horn`` HornMount) and swings toward +Y to open.
``ClawGripper(opening=deg)`` is the assembly; ``opening = 0`` is closed
(pads touching).
"""

from __future__ import annotations

from typing import ClassVar, Dict

from cadbuildr.foundation import Assembly, Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._geom import box, cylinder_z, hole_z, rounded_box
from .brackets import PRINTED, _servo_cut, horn_face_height
from .horns import ServoHorn
from .interfaces import HornMount, ServoPocket
from .kinematics import Posable, attach, drive, mount_servo
from .servos import SERVOS, SPLINES, HobbyServo

__all__ = ["ClawGripper", "ClawJaw", "ClawPalm"]

_JAW_W = 10.0  # moving jaw width
_PAD = 2.0  # each pad's depth toward the other jaw (closed: pads touch)
_BAR_W = 6.0  # fixed bar width
_GAP = 2 * _PAD  # moving jaw body to the fixed bar


def _jaw_z(spec: Dict, t: float) -> float:
    """Height of the horn face (= bottom of the moving jaw) in the palm frame."""
    return t + horn_face_height(spec) - spec["ear_z"]


@part(category="Grippers", name="Claw palm (fixed jaw)")
class ClawPalm(Part):
    """Palm plate with the servo pocket and the fixed jaw.

    Args:
        model: servo that drives the moving jaw.
        length: horn axis to the jaw tips.
        thickness: palm and jaw thickness.
    """

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        length: Num(min=30, max=150, step=1) = 55,
        thickness: Num(min=2, max=6, step=0.5) = 3,
    ):
        spec = SERVOS[model]
        t, L = float(thickness), float(length)
        dx = spec["shaft_dx"]
        front = spec["ear_span"] / 2.0 - dx + 2.0  # clear of the ears
        if L < front + 20.0:
            raise ValueError(
                f"claw length {L} too short for a {model} (min {front + 20:.0f})"
            )
        ly = spec["body_w"] + 2 * (_JAW_W / 2.0 + _GAP + _BAR_W)
        x0 = -dx - spec["ear_span"] / 2.0 - 5.0
        x1 = front + 8.0
        rounded_box(self, (x0 + x1) / 2.0, 0.0, x1 - x0, ly, 3.0, 0.0, t)
        _servo_cut(self, spec, -dx, t)
        zj = _jaw_z(spec, t)
        yb = -(_JAW_W / 2.0 + _GAP + _BAR_W / 2.0)
        box(self, front + 4.0, yb, 8.0, _BAR_W, t - 0.01, zj + t)  # post
        box(self, (front + L) / 2.0, yb, L - front, _BAR_W, zj, zj + t)  # bar
        pad_y = -(_JAW_W / 2.0 + 1.5 * _PAD)
        box(self, L - 7.5, pad_y, 15.0, _PAD, zj, zj + t)  # fixed pad
        self.paint(PRINTED)
        self.model, self.length, self.jaw_z = model, L, zj
        pocket = self.add_anchor(make_anchor("servo", (-dx, 0.0, t)))
        self.add_interface(ServoPocket(frame=spec["frame"]), pocket)
        base = self.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="base"), base)


@part(category="Grippers", name="Claw jaw")
class ClawJaw(Part):
    """Moving jaw screwed on a servo horn, with a pad toward -Y at the tip.

    Args:
        spline: horn spline it is drilled for.
        length: horn axis to the jaw tip.
        thickness: jaw thickness.
    """

    def __init__(
        self,
        spline: OneOf[SPLINES] = "21T",
        length: Num(min=30, max=150, step=1) = 55,
        thickness: Num(min=2, max=6, step=0.5) = 3,
    ):
        t, L = float(thickness), float(length)
        cylinder_z(self, 0.0, 0.0, _JAW_W + 2.0, 0.0, t)
        box(self, L / 2.0, 0.0, L, _JAW_W, 0.0, t)
        box(self, L - 7.5, -(_JAW_W / 2.0 + _PAD / 2.0), 15.0, _PAD, 0.0, t)
        hub = SPLINES[spline]["hub_d"]
        hole_z(self, 0.0, 0.0, 2.2 if spline == "21T" else 3.2, 0.0, t)
        hole_z(self, hub / 2.0 + 3.5, 0.0, 1.4, 0.0, t)
        self.paint("#3c8dde")
        self.length = L
        horn = self.add_anchor(make_anchor("horn", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(HornMount(spline=spline), horn)
        self.add_anchor(make_anchor("tip", (L, 0.0, t / 2.0), z_axis=(1.0, 0.0, 0.0)))


@assembly(
    category="Grippers",
    name="Servo claw gripper",
    configurations={
        "Closed": dict(opening=0),
        "Half open": dict(opening=25),
        "Open": dict(opening=50),
    },
)
class ClawGripper(Posable, Assembly):
    """One-servo claw: palm with a fixed jaw, servo, horn, moving jaw.

    Args:
        model: servo model (palm pocket and horn follow).
        length: jaw length (horn axis to the tips).
        opening: jaw opening angle (deg, 0 = closed).
    """

    POSES: ClassVar[Dict[str, Dict[str, float]]] = {
        "closed": {"opening": 0},
        "half_open": {"opening": 25},
        "open": {"opening": 50},
    }

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        length: Num(min=30, max=150, step=1) = 55,
        opening: Num(min=0, max=80, step=1, unit="deg") = 30,
    ):
        spline = SERVOS[model]["spline"]
        palm = ClawPalm(model=model, length=length)
        self.ground(palm)
        servo = HobbyServo(model=model)
        mount_servo(self, servo, palm.interface("servo"))
        horn = ServoHorn(style="single", spline=spline)
        # 0..80 deg opening: jaws cannot close past the pads
        j = drive(self, servo, horn, opening, name="opening", limits_deg=(0, 80))
        self.add_servo_joint(j, "opening")
        self.jaw = ClawJaw(spline=spline, length=length)
        attach(self, self.jaw, horn)
        self.palm = palm
        self.expose(palm.interface("base"), "base")
