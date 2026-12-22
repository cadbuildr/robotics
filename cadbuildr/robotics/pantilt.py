"""Pan-tilt head on two servos.

base plate (legs) -> pan servo -> pan horn -> cradle bracket -> tilt servo ->
tilt horn -> horn L-bracket (-> HC-SR04). ``pan`` / ``tilt`` are the two
servo angles: change either input and the head turns; ``set_pose`` re-poses
a built head. Every part is placed by ``connect``, so ``check()`` is clean.
"""

from __future__ import annotations

from typing import ClassVar, Dict, Literal

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly

from .brackets import HornBracket, ServoBracket, ServoMountPlate
from .horns import ServoHorn
from .kinematics import Posable, attach, drive, mount_servo, screw_ears
from .sensors import HCSR04
from .servos import SERVOS, HobbyServo

__all__ = ["PanTilt"]


@assembly(
    category="Pan-tilt",
    name="Pan-tilt head",
    configurations={
        "Centre": dict(pan=0, tilt=0),
        "Look left": dict(pan=60, tilt=0),
        "Look up right": dict(pan=-45, tilt=35),
        "Scan down": dict(pan=20, tilt=-40),
    },
)
class PanTilt(Posable, Assembly):
    """Two-servo pan-tilt head with an optional HC-SR04 on the tilt bracket.

    Args:
        model: servo model of both axes (brackets resize with it).
        pan: pan servo angle (deg, 0 = centre).
        tilt: tilt servo angle (deg, 0 = level).
        head: HC-SR04 ultrasonic sensor, or a plain plate for your own camera.
        screws: put stdlib socket screws in every servo ear.
    """

    POSES: ClassVar[Dict[str, Dict[str, float]]] = {
        "centre": {"pan": 0, "tilt": 0},
        "look_left": {"pan": 60, "tilt": 0},
        "look_up_right": {"pan": -45, "tilt": 35},
        "scan_down": {"pan": 20, "tilt": -40},
    }

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        pan: Num(min=-90, max=90, step=1, unit="deg") = 0,
        tilt: Num(min=-90, max=90, step=1, unit="deg") = 0,
        head: Literal["HC-SR04", "plain"] = "HC-SR04",
        screws: bool = False,
    ):
        spline = SERVOS[model]["spline"]
        base = ServoMountPlate(model=model, legs=True)
        self.ground(base)
        pan_servo = HobbyServo(model=model)
        mount_servo(self, pan_servo, base.interface("servo"))
        pan_horn = ServoHorn(style="cross", spline=spline)
        self.add_servo_joint(drive(self, pan_servo, pan_horn, pan, name="pan"), "pan")
        cradle = ServoBracket(model=model)
        attach(self, cradle, pan_horn)
        tilt_servo = HobbyServo(model=model)
        mount_servo(self, tilt_servo, cradle.interface("servo"))
        tilt_horn = ServoHorn(style="double", spline=spline)
        self.add_servo_joint(
            drive(self, tilt_servo, tilt_horn, tilt, name="tilt"), "tilt"
        )
        sensor = head == "HC-SR04"
        reach = 20.0 if spline == "21T" else 28.0
        bracket = HornBracket(
            spline=spline,
            reach=reach,
            height=50 if sensor else 30,
            front="hc-sr04" if sensor else "plain",
        )
        attach(self, bracket, tilt_horn)
        if sensor:
            self.sensor = HCSR04()
            self.connect(self.sensor.interface("face"), bracket.interface("sensor"))
        if screws:
            for s in (pan_servo, tilt_servo):
                screw_ears(self, s)
        self.expose(base.interface("base"), "base")
        self.base_plate, self.head_bracket = base, bracket
        self.servos = {"pan": pan_servo, "tilt": tilt_servo}
