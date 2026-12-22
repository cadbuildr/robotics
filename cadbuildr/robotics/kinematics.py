"""Servo chains: mount a servo, drive a horn, attach a link, pose the result.

The three connects every servo-driven mechanism is made of::

    mount_servo(asm, servo, bracket.interface("servo"))   # ServoFlange -> ServoPocket (rigid)
    hip = drive(asm, servo, horn, angle_deg=20)           # ServoOutput -> HornSpline (revolute)
    attach(asm, link, horn)                               # HornMount  -> HornFace   (rigid)

``drive`` returns a :class:`ServoJoint`: the revolute joint, limited to the
servo's travel (0 = mid-travel), that ``set(deg)`` re-poses live — everything
connected downstream follows. :class:`Posable` gives an assembly named
joints, named poses and ``set_pose``.

Angles outside the travel fail loudly (:class:`ServoTravelError`) before
anything is placed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, ClassVar, Dict, Mapping, Optional, Union

from cadbuildr.foundation import FloatParameter, JointLimits

__all__ = [
    "Posable",
    "ServoJoint",
    "ServoTravelError",
    "attach",
    "drive",
    "mount_servo",
    "screw_ears",
]


class ServoTravelError(ValueError):
    """A servo angle outside the servo's travel."""

    def __init__(self, name: str, angle_deg: float, lo: float, hi: float, model: str):
        self.name, self.angle_deg, self.lo, self.hi = name, angle_deg, lo, hi
        super().__init__(
            f"servo joint '{name}' ({model}): {angle_deg:g} deg is outside its "
            f"travel [{lo:g}, {hi:g}] deg (0 = mid-travel)"
        )


def _iface(x: Any, name: str) -> Any:
    """``x`` if it is an interface node, else ``x.interface(name)``."""
    return x if hasattr(x, "anchor") and hasattr(x, "params") else x.interface(name)


@dataclass
class ServoJoint:
    """A servo's revolute output joint, in degrees.

    The pose angle reads 0 at ``zero_deg`` of servo travel (0 = mid-travel):
    the servo position is ``zero_deg + angle``. ``lo_deg`` / ``hi_deg`` are
    pose-angle limits (already shifted by the zero).
    """

    name: str
    servo: Any
    connection: Any
    lo_deg: float
    hi_deg: float
    sign: float = 1.0
    zero_deg: float = 0.0

    @property
    def joint(self) -> Any:
        return self.connection.joint

    @property
    def angle_deg(self) -> float:
        return self.sign * math.degrees(self.joint.angle.value) - self.zero_deg

    @property
    def servo_deg(self) -> float:
        """Servo position (deg from mid-travel): what you send the servo."""
        return self.angle_deg + self.zero_deg

    def check(self, angle_deg: float) -> float:
        a = float(angle_deg)
        if not (self.lo_deg - 1e-9 <= a <= self.hi_deg + 1e-9):
            raise ServoTravelError(
                self.name,
                a,
                self.lo_deg,
                self.hi_deg,
                getattr(self.servo, "model", "?"),
            )
        return a

    def set(self, angle_deg: float) -> "ServoJoint":
        """Move the servo; everything jointed downstream follows."""
        a = self.check(angle_deg)
        self.joint.set_angle(math.radians(self.sign * (a + self.zero_deg)))
        return self


def mount_servo(asm: Any, servo: Any, pocket: Any, *, name: Optional[str] = None):
    """Seat ``servo`` (its ``flange``) on a ``ServoPocket`` interface."""
    return asm.connect(servo.interface("flange"), pocket, name=name)


def drive(
    asm: Any,
    servo: Any,
    driven: Any,
    angle_deg: float = 0.0,
    *,
    name: Optional[str] = None,
    limits_deg: Optional[tuple] = None,
    reverse: bool = False,
    zero_deg: float = 0.0,
) -> ServoJoint:
    """Put ``driven`` (a horn, or any part with a ``HornSpline`` interface named
    ``spline``) on ``servo``'s output with a revolute joint at ``angle_deg``.

    ``zero_deg`` is the horn clocking: the servo position (deg from
    mid-travel) where the pose angle reads 0 — e.g. a leg built standing
    while its servo sits at -32 deg. ``limits_deg`` narrows the travel, in
    pose angles (e.g. a mechanism that collides beyond +/-60); ``reverse``
    flips the sign so mirrored legs share poses.
    """
    half = getattr(servo, "travel_deg", 180.0) / 2.0
    z = float(zero_deg)
    if abs(z) > half + 1e-9:
        raise ValueError(
            f"zero_deg {z:g} is outside the {getattr(servo, 'model', '?')} travel +/-{half:g} deg"
        )
    lo, hi = limits_deg if limits_deg is not None else (-half - z, half - z)
    if lo + z < -half - 1e-9 or hi + z > half + 1e-9:
        raise ValueError(
            f"limits {limits_deg} (zero {z:g}) exceed the {getattr(servo, 'model', '?')} "
            f"travel +/-{half:g} deg"
        )
    sign = -1.0 if reverse else 1.0
    jname = name or f"{servo.name.value}_output"
    probe = ServoJoint(jname, servo, None, lo, hi, sign, z)
    a = probe.check(angle_deg)
    con = asm.connect(
        _iface(driven, "spline"),
        servo.interface("output"),
        name=jname,
        angle=math.radians(sign * (a + z)),
    )
    joint = con.joint
    lims = sorted((math.radians(sign * (lo + z)), math.radians(sign * (hi + z))))
    joint.limits = JointLimits(
        min=FloatParameter(value=lims[0]), max=FloatParameter(value=lims[1])
    )
    joint.resolve()  # validates the limits
    probe.connection = con
    return probe


def attach(asm: Any, link: Any, horn: Any, *, mount: str = "horn", name=None):
    """Screw ``link`` (its ``HornMount`` interface ``mount``) onto ``horn``."""
    return asm.connect(_iface(link, mount), _iface(horn, "face"), name=name)


def screw_ears(asm: Any, servo: Any, length: Optional[float] = None) -> list:
    """Stdlib socket-head screws in both mounting ears of ``servo``."""
    from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw

    size = servo.spec.get("screw", "M2")
    if size not in DIN912Screw.dimension_table:
        raise KeyError(f"no DIN912 {size} screw in stdlib for {servo.model}")
    ln = length or (8 if size == "M2" else 10)
    return asm.connect_all(
        lambda: DIN912Screw(size=size, length=ln, with_thread=False),
        servo.group("ears"),
    )


class Posable:
    """Mixin for assemblies with named servo joints and named poses.

    Subclasses fill ``self.servo_joints`` (name -> :class:`ServoJoint`) and set
    ``POSES`` (pose name -> {joint: deg}); joints left out of a pose go to 0.
    """

    POSES: ClassVar[Dict[str, Dict[str, float]]] = {}

    def _joints(self) -> Dict[str, ServoJoint]:
        joints = getattr(self, "servo_joints", None)
        if joints is None:
            joints = {}
            object.__setattr__(self, "servo_joints", joints)
        return joints

    def add_servo_joint(self, joint: ServoJoint, name: Optional[str] = None):
        self._joints()[name or joint.name] = joint
        return joint

    @property
    def pose(self) -> Dict[str, float]:
        """Current joint angles (deg)."""
        return {k: round(j.angle_deg, 6) for k, j in self._joints().items()}

    def set_pose(self, pose: Union[str, Mapping[str, float]]) -> Any:
        """Apply a named pose or a {joint: deg} mapping (others go to 0)."""
        if isinstance(pose, str):
            if pose not in self.POSES:
                raise KeyError(
                    f"{type(self).__name__}: unknown pose {pose!r}; known: {sorted(self.POSES)}"
                )
            pose = self.POSES[pose]
        joints = self._joints()
        unknown = set(pose) - set(joints)
        if unknown:
            raise KeyError(
                f"{type(self).__name__}: unknown joints {sorted(unknown)}; known: {sorted(joints)}"
            )
        for k in joints:  # check everything before moving anything
            joints[k].check(pose.get(k, 0.0))
        for k, j in joints.items():
            j.set(pose.get(k, 0.0))
        return self
