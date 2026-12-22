"""Servo-driven links and leg modules (2-DoF and 3-DoF), posable by angle.

Links (all on the XY plane, ``z = 0..thickness``, the driving horn at the
origin, the link along +X):

* ``ServoLink`` — flat link: ``horn`` HornMount under the hub end (and
  ``horn_top`` on the top face), and at ``length`` either a pocket carrying
  the next servo (``end="servo"``: ``servo`` ServoPocket on the top face,
  ``servo_under`` on the bottom face; the next output axis lands at
  ``(length, 0)``) or a rounded tip (``end="tip"``: ``tip`` anchor, +Z out
  along +X). Seats on both faces let a chain alternate sides.
* ``FemurLink`` / ``CurvedFootLink`` — the printed blade femur and sickle
  foot of the Sesame quadruped, parametric (defaults = Sesame), with horn
  interfaces so they ride on SG90 horns.

Leg modules are assemblies of ``servo -> horn -> link -> servo -> horn ->
link``: every pivot is a servo output (revolute, limited to the servo
travel), poses are joint-angle tables (``POSES``, also the manifest
configurations), and ``set_pose`` re-poses a built leg. :func:`servo_leg` is
the same chain as a function, for robots that bring their own links.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, ClassVar, Dict, Literal, Optional

from cadbuildr.foundation import Assembly, Part, make_anchor
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._geom import spline_bore
from ._geom import box, cylinder_z, hole_z, polygon_z, rounded_box, slot_z
from .brackets import CLEAR, ServoBracket
from .horns import ServoHorn
from .interfaces import HornMount, HornSpline, ServoPocket
from .kinematics import Posable, ServoJoint, attach, drive, mount_servo
from .servos import SERVOS, SPLINES, HobbyServo, ear_holes, servo_spec

__all__ = [
    "CurvedFootLink",
    "FemurLink",
    "Leg2DoF",
    "Leg3DoF",
    "LegChain",
    "ServoLink",
    "default_link_length",
    "min_link_length",
    "servo_leg",
    "servo_leg3",
]

PRINTED = "#f2a01e"


def min_link_length(model: str) -> float:
    """Shortest servo-to-servo link whose next servo clears the driving servo
    at any angle (ears included)."""
    s = servo_spec(model)
    span = s.get("ear_span", s["body_l"])
    swing = math.hypot(span / 2.0 + s["shaft_dx"], s["body_w"] / 2.0)
    return swing + s["shaft_dx"] + s["body_l"] / 2.0 + 1.0


def default_link_length(model: str, end: str = "servo") -> float:
    """Auto link length: the shortest collision-free servo-to-servo link
    (at least 45 mm), and 1.2x that for a tip link."""
    base = max(45.0, math.ceil(min_link_length(model)) + 2.0)
    return base if end == "servo" else round(base * 1.2)


def _horn_holes(part, spline: str, t: float) -> None:
    hub = SPLINES[spline]["hub_d"]
    hole_z(part, 0.0, 0.0, 2.2 if spline == "21T" else 3.2, 0.0, t)
    for k in (-1, 1):
        hole_z(
            part, k * (hub / 2.0 + 3.5), 0.0, 1.4 if spline == "21T" else 2.2, 0.0, t
        )


@part(
    category="Links",
    name="Servo link",
    configurations={
        "SG90 femur": dict(model="SG90", length=45, end="servo"),
        "SG90 tibia": dict(model="SG90", length=55, end="tip"),
        "MG996R arm link": dict(model="MG996R", length=80, end="servo"),
    },
)
class ServoLink(Part):
    """Flat printed link driven by a horn at one end, carrying the next servo
    (or ending in a tip) at the other.

    Args:
        model: servo whose horn drives it (and that the far pocket holds).
        length: pivot-to-pivot (or pivot-to-tip) length (0 = auto from the servo).
        end: ``servo`` (pocket for the next servo) or ``tip`` (foot / finger).
        thickness: plate thickness.
        width: link width (0 = servo case width + 10).
    """

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        length: Num(min=0, max=250, step=1) = 0,
        end: Literal["servo", "tip"] = "servo",
        thickness: Num(min=1.5, max=8, step=0.5) = 3,
        width: Num(min=0, max=60, step=1) = 0,
    ):
        spec = servo_spec(model)
        spline = spec["spline"]
        t, L = float(thickness), float(length) or default_link_length(model, end)
        w = float(width) or spec["body_w"] + 10.0
        if end == "servo":
            need = min_link_length(model)
            if L < need:
                raise ValueError(
                    f"ServoLink length {L} too short for a {model} pocket: the two "
                    f"servos collide below {need:.1f} mm"
                )
            cx = L - spec["shaft_dx"]
            x_end = cx + spec.get("ear_span", spec["body_l"]) / 2.0 + 3.0
            rounded_box(
                self, (x_end - w / 2.0) / 2.0, 0.0, x_end + w / 2.0, w, w / 2.5, 0.0, t
            )
            if "ear_span" in spec:
                box(
                    self,
                    cx,
                    0.0,
                    spec["body_l"] + 2 * CLEAR,
                    spec["body_w"] + 2 * CLEAR,
                    -0.01,
                    t + 0.01,
                    cut=True,
                )
                for hx, hy in ear_holes(spec):
                    hole_z(self, cx + hx, hy, spec["ear_hole_d"] * 0.85, 0.0, t)
            pocket = make_anchor("servo", (cx, 0.0, t))
        else:
            tip_w = w * 0.55
            polygon_z(
                self,
                [(0.0, w / 2.0), (L, tip_w / 2.0), (L, -tip_w / 2.0), (0.0, -w / 2.0)],
                0.0,
                t,
            )
            cylinder_z(self, 0.0, 0.0, w, 0.0, t)
            cylinder_z(self, L, 0.0, tip_w, 0.0, t)
            if L > w * 1.6:  # lightening slot
                slot_z(
                    self, w * 0.75, 0.0, L - tip_w, 0.0, tip_w * 0.45, -0.01, t + 0.01
                )
            pocket = None
        _horn_holes(self, spline, t)
        self.paint(PRINTED)

        self.model, self.length, self.end, self.thickness = model, L, end, t
        horn = self.add_anchor(make_anchor("horn", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(HornMount(spline=spline), horn)
        horn_top = self.add_anchor(make_anchor("horn_top", (0.0, 0.0, t)))
        self.add_interface(HornMount(spline=spline), horn_top)
        if pocket is not None:
            self.add_anchor(pocket)
            self.add_interface(ServoPocket(frame=spec["frame"]), pocket)
            under = self.add_anchor(
                make_anchor("servo_under", (cx, 0.0, 0.0), z_down=True)
            )
            self.add_interface(ServoPocket(frame=spec["frame"]), under)
        else:
            self.add_anchor(
                make_anchor(
                    "tip",
                    (L + w * 0.275, 0.0, t / 2.0),
                    z_axis=(1.0, 0.0, 0.0),
                    x_axis=(0.0, 0.0, 1.0),
                )
            )


# ── Sesame-style printed links ──────────────────────────────────────────────
# Defaults are the Sesame quadruped's, so ``FemurLink()`` / ``CurvedFootLink()``
# are drop-in for that project.


def _bar(ax, ay, bx, by, w):
    dx, dy = bx - ax, by - ay
    n = math.hypot(dx, dy) or 1.0
    px, py = -dy / n * w / 2, dx / n * w / 2
    return [
        (ax + px, ay + py),
        (bx + px, by + py),
        (bx - px, by - py),
        (ax - px, ay - py),
    ]


@part(category="Links", name="Blade femur (Sesame)")
class FemurLink(Part):
    """Flat printed femur: a horn lobe and a knee lobe joined by a tapered
    web (the Sesame quadruped's hip link), horn at the origin, knee at
    ``(length, 0)`` nudged ``bend`` off the line.

    Interfaces: ``horn`` / ``horn_top`` HornMount (style ``round4``: the
    4-hole bolt circle, bottom / top of the horn lobe); ``knee_servo`` /
    ``knee_servo_under`` ServoPocket on the top / bottom face — a strap-on
    seat placing an SG90 so its output is coaxial with the knee bore;
    ``knee`` anchor at the knee bore (+Z up).

    Args:
        length: horn-lobe to knee-lobe centre distance.
        wall: blade thickness.
        horn_dia: horn lobe diameter.
        knee_dia: knee lobe diameter.
        waist: web width.
        bend: knee offset sideways (Y) from the horn axis line.
        horn_bolt_circle: radius of the four horn screw holes.
        knee_model: servo the knee seat is placed for.
    """

    def __init__(
        self,
        length: Num(min=15, max=120, step=0.5) = 34.0,
        wall: Num(min=2, max=10, step=0.5) = 5.0,
        horn_dia: Num(min=8, max=30, step=0.5) = 15.0,
        knee_dia: Num(min=6, max=30, step=0.5) = 13.0,
        waist: Num(min=4, max=25, step=0.5) = 9.0,
        bend: Num(min=-20, max=20, step=0.5) = 4.0,
        horn_bolt_circle: Num(min=2, max=12, step=0.1) = 5.6,
        knee_model: OneOf[SERVOS] = "SG90",
    ):
        t = float(wall)
        kx, ky = float(length), float(bend)
        polygon_z(self, _bar(0.0, 0.0, kx, ky, waist), 0.0, t)
        cylinder_z(self, 0.0, 0.0, horn_dia, 0.0, t)
        cylinder_z(self, kx, ky, knee_dia, 0.0, t)
        hole_z(self, 0.0, 0.0, 3.6, 0.0, t)
        hole_z(self, kx, ky, 3.0, 0.0, t)
        for k in range(4):
            a = math.radians(45 + 90 * k)
            hole_z(
                self,
                horn_bolt_circle * math.cos(a),
                horn_bolt_circle * math.sin(a),
                1.6,
                0.0,
                t,
            )
        self.paint(PRINTED)
        spec = servo_spec(knee_model)
        self.length, self.wall, self.knee_model = kx, t, knee_model
        mount = HornMount(spline=spec["spline"], style="round4")
        horn = self.add_anchor(make_anchor("horn", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(mount, horn)
        horn_top = self.add_anchor(make_anchor("horn_top", (0.0, 0.0, t)))
        self.add_interface(HornMount(spline=spec["spline"], style="round4"), horn_top)
        self.add_anchor(make_anchor("knee", (kx, ky, t)))
        ux, uy = kx / math.hypot(kx, ky), ky / math.hypot(kx, ky)
        sx, sy = kx - ux * spec["shaft_dx"], ky - uy * spec["shaft_dx"]
        seat = make_anchor(
            "knee_servo", (sx, sy, t), z_axis=(0.0, 0.0, 1.0), x_axis=(ux, uy, 0.0)
        )
        self.add_anchor(seat)
        self.add_interface(ServoPocket(frame=spec["frame"]), seat)
        under = make_anchor(
            "knee_servo_under",
            (sx, sy, 0.0),
            z_axis=(0.0, 0.0, -1.0),
            x_axis=(ux, uy, 0.0),
        )
        self.add_anchor(under)
        self.add_interface(ServoPocket(frame=spec["frame"]), under)


def _foot_spine(t, length, toe_x, hook):
    return toe_x * t + hook * t**3, -length * t


def _foot_width(t, wk, wm, wt):
    if t < 0.5:
        return wk + (wm - wk) * (t / 0.5)
    return wm + (wt - wm) * ((t - 0.5) / 0.5)


def _swept(spine, width_fn, n=26, t0=0.0, t1=1.0):
    ts = [t0 + (t1 - t0) * i / n for i in range(n + 1)]
    pts = [spine(t) for t in ts]
    left, right = [], []
    for i, (x, y) in enumerate(pts):
        a, b = pts[max(i - 1, 0)], pts[min(i + 1, n)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        ln = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / ln, dx / ln
        hw = width_fn(ts[i]) / 2
        left.append((x + nx * hw, y + ny * hw))
        right.append((x - nx * hw, y - ny * hw))
    return left + right[::-1]


@part(category="Links", name="Curved foot (Sesame)")
class CurvedFootLink(Part):
    """Sickle-shaped printed foot (the Sesame quadruped's shin): a knee hub at
    the origin, the blade sweeping along +X and hooking toward +Y to a round
    toe pad, with a lightening window.

    Interfaces: ``knee`` / ``knee_top`` — ``HornMount`` under / on top of
    the hub (``hub="horn"``: a horn screwed on) or ``HornSpline``
    (``hub="spline"``: printed spline from either face, pressed straight on
    the servo output); ``toe`` anchor at the toe-pad centre.

    Args:
        length: knee to toe along the blade.
        width: blade thickness (extrusion).
        toe_offset: base sideways slope of the toe.
        hook: late hook of the toe.
        knee_dia: knee hub diameter.
        hub: horn-mounted or printed-spline hub.
        spline: output spline the hub fits.
    """

    def __init__(
        self,
        length: Num(min=20, max=150, step=0.5) = 54.0,
        width: Num(min=3, max=20, step=0.5) = 8.5,
        toe_offset: Num(min=-20, max=20, step=0.5) = 5.0,
        hook: Num(min=-30, max=30, step=0.5) = 11.0,
        knee_dia: Num(min=8, max=30, step=0.5) = 15.0,
        hub: Literal["horn", "spline"] = "horn",
        spline: OneOf[SPLINES] = "21T",
    ):
        t = float(width)
        L = float(length)

        def spine(s):  # knee at the origin, blade along +X, hook toward +Y
            y, x = _foot_spine(s, L, toe_offset, hook)
            return -x, y

        wk, wm, wt = knee_dia, knee_dia + 1.0, 7.0
        polygon_z(self, _swept(spine, lambda s: _foot_width(s, wk, wm, wt)), 0.0, t)
        cylinder_z(self, 0.0, 0.0, knee_dia, 0.0, t)
        tx, ty = spine(1.0)
        cylinder_z(self, tx, ty, wt, 0.0, t)
        lo, hi = 8.0 / L, 1.0 - 13.0 / L
        if hi > lo:
            polygon_z(
                self,
                _swept(spine, lambda s: 7.0 * wk / 15.0, n=22, t0=lo, t1=hi),
                -0.01,
                t + 0.01,
                cut=True,
            )
        sp = SPLINES[spline]
        if hub == "spline":
            spline_bore(self, 0.0, 0.0, sp, 0.0, sp["shaft_h"])
            spline_bore(self, 0.0, 0.0, sp, t - sp["shaft_h"], t)
            hole_z(self, 0.0, 0.0, sp["screw_d"] + 0.6, 0.0, t)
        else:
            hole_z(self, 0.0, 0.0, 3.0, 0.0, t)
        self.paint(PRINTED)
        self.length, self.hub = L, hub
        if hub == "spline":
            a = self.add_anchor(
                make_anchor("knee", (0.0, 0.0, sp["shaft_h"]), z_down=True)
            )
            self.add_interface(HornSpline(spline=spline), a)
            b = self.add_anchor(make_anchor("knee_top", (0.0, 0.0, t - sp["shaft_h"])))
            self.add_interface(HornSpline(spline=spline), b)
        else:
            a = self.add_anchor(make_anchor("knee", (0.0, 0.0, 0.0), z_down=True))
            self.add_interface(HornMount(spline=spline), a)
            b = self.add_anchor(make_anchor("knee_top", (0.0, 0.0, t)))
            self.add_interface(HornMount(spline=spline), b)
        self.add_anchor(make_anchor("toe", (tx, ty, t / 2.0)))


# ── Leg chains ──────────────────────────────────────────────────────────────


@dataclass
class LegChain:
    """What :func:`servo_leg` built: servos, horns, links and joints."""

    hip_servo: Any
    knee_servo: Any
    femur: Any
    foot: Any
    hip: ServoJoint
    knee: ServoJoint
    horns: list = field(default_factory=list)
    coxa: Optional[ServoJoint] = None
    coxa_servo: Any = None
    cradle: Any = None

    @property
    def toe(self) -> Any:
        """The foot's contact anchor (``tip`` of a ServoLink, ``toe`` of a foot)."""
        names = {a.name.value for a in self.foot.anchors}
        return self.foot.anchor("tip" if "tip" in names else "toe")


def _mount_style(iface: Any) -> Optional[str]:
    import json

    return json.loads(iface.params.value or "{}").get("style")


def servo_leg(
    asm: Any,
    hip_servo: Any,
    femur: Any,
    foot: Any,
    *,
    model: str = "SG90",
    hip: float = 0.0,
    knee: float = 0.0,
    horn_style: Optional[str] = None,
    femur_seat: str = "servo",
    femur_mount: str = "horn",
    foot_mount: str = "horn",
    prefix: str = "",
    reverse: bool = False,
    hip_zero: float = 0.0,
    knee_zero: float = 0.0,
    knee_reverse: Optional[bool] = None,
) -> LegChain:
    """Hip servo (already placed in ``asm``) -> horn -> ``femur`` -> knee servo
    (on ``femur.interface(femur_seat)``) -> horn -> ``foot``.

    ``foot_mount`` names the foot's interface: a ``HornMount`` gets a horn in
    between, a ``HornSpline`` is pressed straight on the knee servo output.
    ``reverse`` mirrors the joint signs (right-hand legs share left poses;
    ``knee_reverse`` overrides it for the knee). ``hip_zero`` / ``knee_zero``
    are the horn clockings (servo deg where the pose reads 0, see
    :func:`~.kinematics.drive`). ``femur_mount`` picks the femur face the hip
    horn is screwed to (``horn`` / ``horn_top``).
    """
    spline = servo_spec(model)["spline"]
    krev = reverse if knee_reverse is None else knee_reverse
    if horn_style is None:  # the horn the femur is drilled for, else a double arm
        horn_style = _mount_style(femur.interface(femur_mount)) or "double"
    h1 = ServoHorn(style=horn_style, spline=spline)
    hip_j = drive(
        asm, hip_servo, h1, hip, name=f"{prefix}hip", reverse=reverse, zero_deg=hip_zero
    )
    attach(asm, femur, h1, mount=femur_mount)
    knee_servo = HobbyServo(model=model)
    mount_servo(asm, knee_servo, femur.interface(femur_seat))
    horns = [h1]
    foot_iface = foot.interface(foot_mount)
    if foot_iface.type.value == "HornSpline":
        knee_j = drive(
            asm,
            knee_servo,
            foot_iface,
            knee,
            name=f"{prefix}knee",
            reverse=krev,
            zero_deg=knee_zero,
        )
    else:
        h2 = ServoHorn(style=_mount_style(foot_iface) or horn_style, spline=spline)
        knee_j = drive(
            asm,
            knee_servo,
            h2,
            knee,
            name=f"{prefix}knee",
            reverse=krev,
            zero_deg=knee_zero,
        )
        attach(asm, foot, h2, mount=foot_mount)
        horns.append(h2)
    return LegChain(hip_servo, knee_servo, femur, foot, hip_j, knee_j, horns)


def servo_leg3(
    asm: Any,
    coxa_servo: Any,
    femur: Any,
    foot: Any,
    *,
    model: str = "SG90",
    coxa: float = 0.0,
    hip: float = 0.0,
    knee: float = 0.0,
    prefix: str = "",
    reverse: bool = False,
    coxa_zero: float = 0.0,
    coxa_reverse: Optional[bool] = None,
    hip_zero: float = 0.0,
    knee_zero: float = 0.0,
    **leg_kw: Any,
) -> LegChain:
    """A leg with a turning hip: coxa servo (already placed) -> cross horn ->
    :class:`~.brackets.ServoBracket` cradle -> hip servo -> the
    :func:`servo_leg` chain. ``coxa`` yaws the whole leg; the returned chain
    has ``coxa`` / ``coxa_servo`` / ``cradle`` set (``leg_kw`` go to
    :func:`servo_leg`)."""
    spline = servo_spec(model)["spline"]
    h0 = ServoHorn(style="cross", spline=spline)
    coxa_j = drive(
        asm,
        coxa_servo,
        h0,
        coxa,
        name=f"{prefix}coxa",
        reverse=reverse if coxa_reverse is None else coxa_reverse,
        zero_deg=coxa_zero,
    )
    cradle = ServoBracket(model=model)
    attach(asm, cradle, h0)
    hip_servo = HobbyServo(model=model)
    mount_servo(asm, hip_servo, cradle.interface("servo"))
    chain = servo_leg(
        asm,
        hip_servo,
        femur,
        foot,
        model=model,
        hip=hip,
        knee=knee,
        prefix=prefix,
        reverse=reverse,
        hip_zero=hip_zero,
        knee_zero=knee_zero,
        **leg_kw,
    )
    chain.horns.insert(0, h0)
    chain.coxa, chain.coxa_servo, chain.cradle = coxa_j, coxa_servo, cradle
    return chain


_DEG = dict(min=-90, max=90, step=1, unit="deg")


@assembly(
    category="Legs",
    name="2-DoF servo leg",
    configurations={
        "Straight": dict(hip=0, knee=0),
        "Stand": dict(hip=-30, knee=70),
        "Crouch": dict(hip=-60, knee=90),
        "Step": dict(hip=25, knee=45),
    },
)
class Leg2DoF(Posable, Assembly):
    """Planar 2-DoF leg: hip servo -> femur link -> knee servo -> tibia.

    The hip servo is the grounded base; ``mount`` (its ears) is exposed so a
    robot body connects the leg; ``toe`` is the tibia tip.

    Args:
        model: servo model of both joints.
        femur_length: hip to knee axis (0 = auto from the servo).
        tibia_length: knee axis to the tip (0 = auto).
        hip: hip servo angle (deg, 0 = mid-travel).
        knee: knee servo angle (deg).
        horn: horn style on both outputs.
    """

    POSES: ClassVar[Dict[str, Dict[str, float]]] = {
        "straight": {"hip": 0, "knee": 0},
        "stand": {"hip": -30, "knee": 70},
        "crouch": {"hip": -60, "knee": 90},
        "step": {"hip": 25, "knee": 45},
    }

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        femur_length: Num(min=0, max=200, step=1) = 0,
        tibia_length: Num(min=0, max=250, step=1) = 0,
        hip: Num(**_DEG) = 0,
        knee: Num(**_DEG) = 0,
        horn: Literal["single", "double", "cross", "disc"] = "double",
    ):
        hip_servo = HobbyServo(model=model)
        self.ground(hip_servo)
        femur = ServoLink(model=model, length=femur_length, end="servo")
        tibia = ServoLink(model=model, length=tibia_length, end="tip")
        self.chain = servo_leg(
            self,
            hip_servo,
            femur,
            tibia,
            model=model,
            hip=hip,
            knee=knee,
            horn_style=horn,
        )
        self.add_servo_joint(self.chain.hip, "hip")
        self.add_servo_joint(self.chain.knee, "knee")
        self.expose(hip_servo.interface("flange"), "mount")
        self.model = model


@assembly(
    category="Legs",
    name="3-DoF servo leg",
    configurations={
        "Neutral": dict(coxa=0, femur=0, tibia=0),
        "Stand": dict(coxa=0, femur=-30, tibia=75),
        "Reach": dict(coxa=30, femur=20, tibia=20),
        "Lift": dict(coxa=-20, femur=-60, tibia=90),
    },
)
class Leg3DoF(Posable, Assembly):
    """Hexapod / quadruped 3-DoF leg: coxa (yaw) servo -> cradle bracket with
    the femur servo -> femur link -> tibia servo -> tibia.

    The coxa servo is the grounded base (``mount`` exposed, output up);
    ``toe`` is the tibia tip.

    Args:
        model: servo model of all three joints.
        femur_length: femur axis to tibia axis (0 = auto).
        tibia_length: tibia axis to the tip (0 = auto).
        coxa: coxa (yaw) angle, deg.
        femur: femur (lift) angle, deg.
        tibia: tibia (knee) angle, deg.
    """

    POSES: ClassVar[Dict[str, Dict[str, float]]] = {
        "neutral": {"coxa": 0, "femur": 0, "tibia": 0},
        "stand": {"coxa": 0, "femur": -30, "tibia": 75},
        "reach": {"coxa": 30, "femur": 20, "tibia": 20},
        "lift": {"coxa": -20, "femur": -60, "tibia": 90},
    }

    def __init__(
        self,
        model: OneOf[SERVOS] = "SG90",
        femur_length: Num(min=0, max=200, step=1) = 0,
        tibia_length: Num(min=0, max=250, step=1) = 0,
        coxa: Num(**_DEG) = 0,
        femur: Num(**_DEG) = 0,
        tibia: Num(**_DEG) = 0,
    ):
        coxa_servo = HobbyServo(model=model)
        self.ground(coxa_servo)
        self.coxa_servo = coxa_servo
        link = ServoLink(model=model, length=femur_length, end="servo")
        tib = ServoLink(model=model, length=tibia_length, end="tip")
        self.chain = servo_leg3(
            self, coxa_servo, link, tib, model=model, coxa=coxa, hip=femur, knee=tibia
        )
        self.add_servo_joint(self.chain.coxa, "coxa")
        self.add_servo_joint(self.chain.hip, "femur")
        self.add_servo_joint(self.chain.knee, "tibia")
        self.expose(coxa_servo.interface("flange"), "mount")
        self.model = model
