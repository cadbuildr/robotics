"""Robotics interface types and their mate rules.

Conventions (every anchor's +Z is the outward normal of its face, foundation's
rule): a mate is face to face (``flip``), and the child's anchor +X lines up
with the parent's +X (clocking).

Servos
    ``ServoFlange(frame)`` (underside of a servo's mounting ears, or the
    bottom face of an earless bus servo; +X toward the output shaft) <->
    ``ServoPocket(frame)`` (the bracket face the ears land on): rigid, same
    ``frame`` (``micro`` = SG90 / MG90S, ``standard`` = MG996R / DS3218,
    ``sts3215``).

    ``ServoOutput(spline)`` (output shaft tip, +Z out of the servo) <->
    ``HornSpline(spline)`` (bottom of a horn's splined bore): **revolute**,
    same ``spline``. The joint's ``angle`` is the servo position (0 =
    mid-travel); :func:`cadbuildr.robotics.kinematics.drive` sets the travel
    limits from the servo model.

    ``HornFace(spline, style)`` (top of a horn) <-> ``HornMount(spline,
    style)`` (the face of a link or bracket screwed onto a horn): rigid.
    ``None`` on either side matches anything.

Motors and wheels
    ``MotorFace(model)`` (gear-motor mounting face) <-> ``MotorMount(model)``
    (bracket face): rigid, same ``model`` (``TT``, ``N20``).
    ``MotorShaft(shaft)`` (where a hub seats on the output shaft, +Z out
    along the shaft) <-> ``WheelBore(shaft)`` (inner face of a wheel hub):
    **revolute**, same ``shaft`` (``TT-D5.4``, ``N20-D3``).

Sensors
    ``SensorFace(model)`` (the face of a sensor board that lands on its
    bracket) <-> ``SensorMount(model)`` (bracket face): rigid, same ``model``
    (``HC-SR04``).

Plates, decks and boards mate with the core ``PlaneFace`` <-> ``PlaneFace``
rule; mounting screws use the core ``ScrewHead`` <-> ``ScrewHole`` rule
(stdlib screws).
"""

from __future__ import annotations

from cadbuildr.foundation.interfaces import Interface, mate_rule

__all__ = [
    "HornFace",
    "HornMount",
    "HornSpline",
    "MotorFace",
    "MotorMount",
    "MotorShaft",
    "SensorFace",
    "SensorMount",
    "ServoFlange",
    "ServoOutput",
    "ServoPocket",
    "WheelBore",
]


class ServoFlange(Interface):
    """Underside of a servo's mounting ears (+Z down, +X toward the output)."""

    PARAMS = ("frame", "model")
    ROLE = "male"


class ServoPocket(Interface):
    """Bracket face a servo's ears land on (+Z toward the servo top)."""

    PARAMS = ("frame",)
    ROLE = "female"


class ServoOutput(Interface):
    """Servo output shaft tip (+Z out along the output axis)."""

    PARAMS = ("spline", "model")
    ROLE = "male"
    AXISYMMETRIC = True


class HornSpline(Interface):
    """Bottom of a horn's splined bore (+Z toward the servo)."""

    PARAMS = ("spline",)
    ROLE = "female"
    AXISYMMETRIC = True


class HornFace(Interface):
    """Top face of a servo horn (+Z away from the servo, +X along arm 1)."""

    PARAMS = ("spline", "style")
    ROLE = "male"


class HornMount(Interface):
    """Face of a link / bracket that is screwed onto a horn (+Z toward the horn)."""

    PARAMS = ("spline", "style")
    ROLE = "female"


class MotorFace(Interface):
    """Gear-motor mounting face at its hole pattern (+Z out of the face)."""

    PARAMS = ("model",)
    ROLE = "male"


class MotorMount(Interface):
    """Motor bracket face (+Z toward the motor)."""

    PARAMS = ("model",)
    ROLE = "female"


class MotorShaft(Interface):
    """Seat of a hub on a gear-motor output shaft (+Z out along the shaft)."""

    PARAMS = ("shaft",)
    ROLE = "male"
    AXISYMMETRIC = True


class WheelBore(Interface):
    """Inner face of a wheel hub around its bore (+Z toward the motor)."""

    PARAMS = ("shaft",)
    ROLE = "female"
    AXISYMMETRIC = True


class SensorFace(Interface):
    """Face of a sensor board that lands on its bracket, at the board centre
    (+Z out of that face; the transducer side of an HC-SR04, which looks
    through the bracket windows)."""

    PARAMS = ("model",)
    ROLE = "male"


class SensorMount(Interface):
    """Sensor bracket face (+Z toward the sensor)."""

    PARAMS = ("model",)
    ROLE = "female"


@mate_rule(ServoFlange, ServoPocket, equal=["frame"])
def servo_in_pocket(flange, pocket, ctx):
    """A servo's ears seat on a bracket face of the same frame size."""
    return None


@mate_rule(ServoOutput, HornSpline, joint="revolute", equal=["spline"])
def horn_on_output(output, spline, ctx):
    """A horn pressed on a servo output spline: turns with the servo."""
    return None


@mate_rule(HornFace, HornMount, equal=["spline", "style"])
def link_on_horn(face, mount, ctx):
    """A link or bracket screwed onto a horn face."""
    return None


@mate_rule(MotorFace, MotorMount, equal=["model"])
def motor_on_mount(face, mount, ctx):
    """A gear motor bolted to its bracket."""
    return None


@mate_rule(WheelBore, MotorShaft, joint="revolute", equal=["shaft"])
def wheel_on_shaft(bore, shaft, ctx):
    """A wheel hub pressed on a gear-motor shaft: spins with it."""
    return None


@mate_rule(SensorFace, SensorMount, equal=["model"])
def sensor_on_mount(face, mount, ctx):
    """A sensor board on its bracket."""
    return None
