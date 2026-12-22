"""Pure kinematics and sizing math for the mechanisms library (no CAD).

Everything here is plain Python on floats, so agents and tests can size a
mechanism before building it. Units: millimetres, radians unless a name ends
in ``_deg``.

* Linkages: :func:`grashof` (crank / rocker classification),
  :func:`fourbar_pose`, :func:`fourbar_input_range`,
  :func:`transmission_angle`, :func:`slider_crank_pose`,
  :func:`scotch_yoke_x`.
* Cams: motion laws (:data:`MOTION_LAWS`), :class:`CamProgram`
  (dwell-rise-dwell-return), pitch curves / profiles per follower,
  :func:`cam_pressure_angle`.
* Geneva drive: :func:`geneva_geometry`, :func:`geneva_wheel_angle`.
* Gear trains: :func:`planetary_check`, :func:`compound_ratio`,
  :func:`worm_ratio`.
* Belts and screws: :func:`belt_length`, :func:`belt_center_distance`,
  :func:`lead_travel`.
* Flexures and lifts: :func:`notch_hinge_stiffness`,
  :func:`parallel_flexure_stiffness`, :func:`scissor_lift_height`.

Errors are named (:class:`MechanismError` and subclasses) and say what to
change.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Literal, Optional, Sequence, Tuple

TAU = 2.0 * math.pi

__all__ = [
    "MechanismError",
    "LinkageLockError",
    "GearTrainError",
    "CamError",
    "GrashofResult",
    "grashof",
    "FourBarPose",
    "fourbar_pose",
    "fourbar_input_range",
    "transmission_angle",
    "SliderCrankPose",
    "slider_crank_pose",
    "slider_crank_stroke",
    "scotch_yoke_x",
    "MOTION_LAWS",
    "CamSegment",
    "CamProgram",
    "cam_pitch_radius",
    "cam_profile_points",
    "cam_pressure_angle",
    "GenevaGeometry",
    "geneva_geometry",
    "geneva_wheel_angle",
    "PlanetaryCheck",
    "planetary_check",
    "compound_ratio",
    "worm_ratio",
    "belt_length",
    "belt_center_distance",
    "timing_pulley_pitch_diameter",
    "lead_travel",
    "rack_travel",
    "notch_hinge_stiffness",
    "parallel_flexure_stiffness",
    "scissor_lift_height",
    "coupler_point_xy",
    "fourbar_coupler_curve",
    "fourbar_velocity_ratio",
    "watt_linkage",
    "WormGeometry",
    "worm_geometry",
    "compound_layout_check",
    "ratchet_outline_radius",
    "ratchet_pawl_angle",
]


class MechanismError(ValueError):
    """Base of the errors this library raises for impossible mechanisms."""


class LinkageLockError(MechanismError):
    """The linkage cannot be assembled at the requested input angle."""


class GearTrainError(MechanismError):
    """Tooth counts that cannot mesh / assemble."""


class CamError(MechanismError):
    """A cam program or follower that cannot work (undercut, gaps...)."""


# --------------------------------------------------------------------------- #
# Four-bar linkage
# --------------------------------------------------------------------------- #

GrashofKind = Literal[
    "crank-rocker",
    "double-crank",
    "rocker-crank",
    "double-rocker",
    "change-point",
    "triple-rocker",
]


@dataclass(frozen=True)
class GrashofResult:
    """Grashof classification of a four-bar (ground, crank, coupler, rocker).

    ``grashof``: ``s + l < p + q`` (at least one link turns fully);
    ``kind``: what the *input* (crank) and *output* (rocker) links do.
    """

    grashof: bool
    kind: str
    shortest: str
    s_plus_l: float
    p_plus_q: float

    @property
    def crank_turns_fully(self) -> bool:
        return self.kind in ("crank-rocker", "double-crank")

    @property
    def output_turns_fully(self) -> bool:
        return self.kind in ("rocker-crank", "double-crank")


def grashof(
    ground: float, crank: float, coupler: float, rocker: float, tol: float = 1e-9
) -> GrashofResult:
    """Grashof check and crank / rocker classification of a four-bar.

    Links are named by position: ``ground`` (fixed, between the two ground
    pivots), ``crank`` (input, on ground pivot A), ``coupler`` (floating),
    ``rocker`` (output, on ground pivot D).
    """
    links = {"ground": ground, "crank": crank, "coupler": coupler, "rocker": rocker}
    for name, value in links.items():
        if not value > 0:
            raise MechanismError(f"four-bar {name} length must be > 0 (got {value})")
    longest = max(links.values())
    if longest >= sum(links.values()) - longest:
        raise LinkageLockError(
            f"four-bar cannot close: the longest link ({longest:g}) must be "
            "shorter than the sum of the other three"
        )
    ordered = sorted(links.items(), key=lambda kv: kv[1])
    shortest = ordered[0][0]
    s, l = ordered[0][1], ordered[-1][1]
    p, q = ordered[1][1], ordered[2][1]
    if abs((s + l) - (p + q)) <= tol * max(1.0, l):
        kind = "change-point"
        is_g = True
    elif s + l < p + q:
        is_g = True
        kind = {
            "ground": "double-crank",
            "crank": "crank-rocker",
            "rocker": "rocker-crank",
            "coupler": "double-rocker",
        }[shortest]
    else:
        is_g = False
        kind = "triple-rocker"
    return GrashofResult(is_g, kind, shortest, s + l, p + q)


@dataclass(frozen=True)
class FourBarPose:
    """A solved four-bar pose (ground pivots A = (0, 0), D = (ground, 0)).

    ``theta2`` crank angle, ``theta3`` coupler angle, ``theta4`` rocker
    angle, all absolute (from +X); ``b`` the crank / coupler pin, ``c`` the
    coupler / rocker pin.
    """

    theta2: float
    theta3: float
    theta4: float
    b: Tuple[float, float]
    c: Tuple[float, float]


def _circle_intersection(
    p0: Tuple[float, float],
    r0: float,
    p1: Tuple[float, float],
    r1: float,
    side: int,
) -> Optional[Tuple[float, float]]:
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    d = math.hypot(dx, dy)
    if d < 1e-12 or d > r0 + r1 + 1e-9 or d < abs(r0 - r1) - 1e-9:
        return None
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(max(r0 * r0 - a * a, 0.0))
    mx, my = p0[0] + a * dx / d, p0[1] + a * dy / d
    # side=+1: left of p0 -> p1
    return (mx - side * h * dy / d, my + side * h * dx / d)


def fourbar_pose(
    ground: float,
    crank: float,
    coupler: float,
    rocker: float,
    theta2: float,
    branch: Literal["open", "crossed"] = "open",
) -> FourBarPose:
    """Solve the four-bar at crank angle ``theta2`` (rad, from +X).

    ``branch="open"`` puts the coupler / rocker pin C on the left of B -> D
    (the usual uncrossed assembly); ``"crossed"`` on the right. Raises
    :class:`LinkageLockError` when the links cannot reach at that angle (a
    rocker input past its limit: see :func:`fourbar_input_range`).
    """
    if branch not in ("open", "crossed"):
        raise MechanismError(f"branch must be 'open' or 'crossed' (got {branch!r})")
    grashof(ground, crank, coupler, rocker)
    b = (crank * math.cos(theta2), crank * math.sin(theta2))
    d = (float(ground), 0.0)
    c = _circle_intersection(b, coupler, d, rocker, 1 if branch == "open" else -1)
    if c is None:
        lo_hi = fourbar_input_range(ground, crank, coupler, rocker)
        span = (
            "any angle"
            if lo_hi is None
            else f"{math.degrees(lo_hi[0]):.1f}..{math.degrees(lo_hi[1]):.1f} deg"
        )
        raise LinkageLockError(
            f"four-bar ({ground:g}, {crank:g}, {coupler:g}, {rocker:g}) cannot "
            f"assemble at crank angle {math.degrees(theta2):.1f} deg; the crank "
            f"reaches {span}"
        )
    theta3 = math.atan2(c[1] - b[1], c[0] - b[0])
    theta4 = math.atan2(c[1] - d[1], c[0] - d[0])
    return FourBarPose(theta2, theta3, theta4, b, c)


def fourbar_input_range(
    ground: float, crank: float, coupler: float, rocker: float
) -> Optional[Tuple[float, float]]:
    """Crank angles (rad, ``(lo, hi)`` with ``lo < hi``) where the linkage
    assembles, or ``None`` when the crank turns fully.

    The distance B-D must stay within ``|coupler - rocker| .. coupler +
    rocker``; by the cosine rule that bounds ``cos(theta2)``.
    """
    g, a = float(ground), float(crank)

    def cos_for(dist: float) -> float:
        return (a * a + g * g - dist * dist) / (2 * a * g)

    c_max = cos_for(abs(coupler - rocker))  # nearest allowed B-D -> max cos
    c_min = cos_for(coupler + rocker)
    lo = math.acos(max(-1.0, min(1.0, c_max))) if c_max < 1 else 0.0
    hi = math.acos(max(-1.0, min(1.0, c_min))) if c_min > -1 else math.pi
    if lo <= 1e-12 and hi >= math.pi - 1e-12:
        return None
    if lo > hi:
        raise LinkageLockError("four-bar never assembles")
    # Symmetric about the ground line; report the upper half (0..pi).
    return (lo, hi)


def transmission_angle(pose: FourBarPose) -> float:
    """Angle between coupler and rocker (rad, folded to 0..pi/2): below
    ~40 deg the linkage binds."""
    mu = abs(pose.theta4 - pose.theta3) % math.pi
    return min(mu, math.pi - mu)


# --------------------------------------------------------------------------- #
# Slider-crank and scotch yoke
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class SliderCrankPose:
    """Slider-crank pose: slider position ``x`` along +X, rod angle ``phi``."""

    theta: float
    x: float
    phi: float
    pin: Tuple[float, float]


def slider_crank_pose(
    crank: float, rod: float, theta: float, offset: float = 0.0
) -> SliderCrankPose:
    """Slider position for crank angle ``theta`` (crank pivot at the origin,
    slider line ``y = offset`` along +X)."""
    if not (crank > 0 and rod > 0):
        raise MechanismError("crank and rod lengths must be > 0")
    if rod < crank + abs(offset):
        raise LinkageLockError(
            f"slider-crank rod ({rod:g}) must be at least crank + offset "
            f"({crank + abs(offset):g}) for the crank to turn fully"
        )
    px, py = crank * math.cos(theta), crank * math.sin(theta)
    dy = offset - py
    x = px + math.sqrt(rod * rod - dy * dy)
    phi = math.atan2(offset - py, x - px)
    return SliderCrankPose(theta, x, phi, (px, py))


def slider_crank_stroke(crank: float, rod: float, offset: float = 0.0) -> float:
    """Slider stroke (mm). ``2 * crank`` when ``offset == 0``."""
    far = math.sqrt((rod + crank) ** 2 - offset**2)
    near = math.sqrt((rod - crank) ** 2 - offset**2)
    return far - near


def scotch_yoke_x(crank: float, theta: float) -> float:
    """Yoke position: pure harmonic motion ``crank * cos(theta)``."""
    return crank * math.cos(theta)


# --------------------------------------------------------------------------- #
# Cams
# --------------------------------------------------------------------------- #


def _harmonic(u: float) -> Tuple[float, float, float]:
    return (
        (1 - math.cos(math.pi * u)) / 2,
        math.pi / 2 * math.sin(math.pi * u),
        math.pi**2 / 2 * math.cos(math.pi * u),
    )


def _cycloidal(u: float) -> Tuple[float, float, float]:
    return (
        u - math.sin(TAU * u) / TAU,
        1 - math.cos(TAU * u),
        TAU * math.sin(TAU * u),
    )


def _poly345(u: float) -> Tuple[float, float, float]:
    return (
        10 * u**3 - 15 * u**4 + 6 * u**5,
        30 * u**2 - 60 * u**3 + 30 * u**4,
        60 * u - 180 * u**2 + 120 * u**3,
    )


def _uniform(u: float) -> Tuple[float, float, float]:
    return (u, 1.0, 0.0)


#: Normalised rise laws ``u in [0, 1] -> (s, ds/du, d2s/du2)``, ``s(0)=0``,
#: ``s(1)=1``. ``cycloidal`` and ``polynomial_345`` have zero acceleration at
#: both ends (no jerk spikes); ``harmonic`` has finite acceleration jumps;
#: ``uniform`` (constant velocity) has infinite ones (only for slow cams).
MOTION_LAWS: Dict[str, Callable[[float], Tuple[float, float, float]]] = {
    "cycloidal": _cycloidal,
    "harmonic": _harmonic,
    "polynomial_345": _poly345,
    "uniform": _uniform,
}


@dataclass(frozen=True)
class CamSegment:
    """One segment of a cam program: ``kind`` is ``"dwell"``, ``"rise"`` or
    ``"return"``; ``span`` in radians of cam rotation."""

    kind: str
    span: float
    law: str = "cycloidal"


@dataclass
class CamProgram:
    """Follower lift as a function of cam angle (the motion law of a disc cam).

    ``CamProgram.dwell_rise_dwell_return(lift, rise_deg, dwell_deg,
    return_deg, law)`` covers most cams; segments must add up to 360 deg.
    """

    lift: float
    segments: List[CamSegment] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.lift > 0:
            raise CamError(f"cam lift must be > 0 (got {self.lift})")
        total = sum(s.span for s in self.segments)
        if not math.isclose(total, TAU, abs_tol=1e-6):
            raise CamError(
                f"cam segments must add up to 360 deg (got {math.degrees(total):.3f})"
            )
        for s in self.segments:
            if s.kind not in ("dwell", "rise", "return"):
                raise CamError(f"unknown cam segment kind {s.kind!r}")
            if s.kind != "dwell" and s.law not in MOTION_LAWS:
                raise CamError(
                    f"unknown motion law {s.law!r} (one of {sorted(MOTION_LAWS)})"
                )
            if not s.span >= 0:
                raise CamError("cam segment spans must be >= 0")

    @classmethod
    def dwell_rise_dwell_return(
        cls,
        lift: float,
        rise_deg: float = 120.0,
        dwell_top_deg: float = 60.0,
        return_deg: float = 120.0,
        law: str = "cycloidal",
    ) -> "CamProgram":
        """Rise, dwell at the top, return, dwell at the bottom for the rest."""
        bottom = 360.0 - rise_deg - dwell_top_deg - return_deg
        if bottom < -1e-9:
            raise CamError(
                f"rise + top dwell + return = "
                f"{rise_deg + dwell_top_deg + return_deg:g} deg exceeds 360"
            )
        segs = [
            CamSegment("rise", math.radians(rise_deg), law),
            CamSegment("dwell", math.radians(dwell_top_deg)),
            CamSegment("return", math.radians(return_deg), law),
            CamSegment("dwell", math.radians(max(bottom, 0.0))),
        ]
        return cls(lift=float(lift), segments=[s for s in segs if s.span > 0])

    def evaluate(self, theta: float) -> Tuple[float, float, float]:
        """``(s, ds/dtheta, d2s/dtheta2)`` at cam angle ``theta`` (rad)."""
        t = theta % TAU
        level = 0.0
        start = 0.0
        for seg in self.segments:
            end = start + seg.span
            if t <= end + 1e-12 or seg is self.segments[-1]:
                if seg.kind == "dwell" or seg.span == 0:
                    return (level * self.lift, 0.0, 0.0)
                u = min(max((t - start) / seg.span, 0.0), 1.0)
                s, v, a = MOTION_LAWS[seg.law](u)
                sign = 1.0 if seg.kind == "rise" else -1.0
                base = 0.0 if seg.kind == "rise" else 1.0
                return (
                    (base + sign * s) * self.lift,
                    sign * v * self.lift / seg.span,
                    sign * a * self.lift / seg.span**2,
                )
            if seg.kind == "rise":
                level = 1.0
            elif seg.kind == "return":
                level = 0.0
            start = end
        return (level * self.lift, 0.0, 0.0)  # pragma: no cover

    def lift_at(self, theta: float) -> float:
        return self.evaluate(theta)[0]


FollowerKind = Literal["roller", "flat", "knife"]


def cam_pitch_radius(
    program: CamProgram,
    base_radius: float,
    theta: float,
    follower: str = "roller",
    roller_radius: float = 0.0,
) -> float:
    """Distance from the cam axis to the follower reference point when the
    follower (on a radial line) looks at cam angle ``theta``: roller centre,
    flat face or knife tip."""
    s = program.lift_at(theta)
    if follower == "roller":
        return base_radius + roller_radius + s
    if follower in ("flat", "knife"):
        return base_radius + s
    raise CamError(f"unknown follower {follower!r} (roller, flat or knife)")


def cam_profile_points(
    program: CamProgram,
    base_radius: float,
    follower: str = "roller",
    roller_radius: float = 0.0,
    samples: int = 180,
) -> List[Tuple[float, float]]:
    """Closed cam outline (counter-clockwise, cam frame) for a radial
    follower: the polar curve ``rb + s`` for a knife edge, the inner
    envelope of the roller circles along the pitch curve for a roller, the
    envelope of the face lines for a flat-faced follower.

    Raises :class:`CamError` on an undercut profile (raise the base radius).
    """
    if not base_radius > 0:
        raise CamError("cam base radius must be > 0")
    pts: List[Tuple[float, float]] = []
    for i in range(samples):
        th = TAU * i / samples
        s, ds, d2s = program.evaluate(th)
        c, sn = math.cos(th), math.sin(th)
        if follower == "knife":
            r = base_radius + s
            pts.append((r * c, r * sn))
        elif follower == "flat":
            r = base_radius + s
            if r + d2s <= 0:
                raise CamError(
                    f"flat-faced follower undercuts the cam at "
                    f"{math.degrees(th):.0f} deg (rb + s + s'' = {r + d2s:.2f}); "
                    "increase base_radius or soften the motion law"
                )
            pts.append((r * c - ds * sn, r * sn + ds * c))
        elif follower == "roller":
            if not roller_radius > 0:
                raise CamError("a roller follower needs roller_radius > 0")
            rp = base_radius + roller_radius + s
            # Pitch-curve point and its outward normal.
            x, y = rp * c, rp * sn
            tx, ty = ds * c - rp * sn, ds * sn + rp * c
            n = math.hypot(tx, ty)
            nx, ny = ty / n, -tx / n
            pts.append((x - roller_radius * nx, y - roller_radius * ny))
        else:
            raise CamError(f"unknown follower {follower!r} (roller, flat or knife)")
    if follower == "roller":
        _check_roller_undercut(program, base_radius, roller_radius, samples)
    return pts


def _check_roller_undercut(
    program: CamProgram, base_radius: float, roller_radius: float, samples: int
) -> None:
    for i in range(samples):
        th = TAU * i / samples
        s, ds, d2s = program.evaluate(th)
        r = base_radius + roller_radius + s
        num = (r * r + ds * ds) ** 1.5
        den = r * r + 2 * ds * ds - r * d2s
        if den > 0 and num / den < roller_radius - 1e-9:
            raise CamError(
                f"roller (r={roller_radius:g}) undercuts the cam at "
                f"{math.degrees(th):.0f} deg (pitch curvature radius "
                f"{num / den:.2f}); use a smaller roller or a larger base radius"
            )


def cam_pressure_angle(
    program: CamProgram,
    base_radius: float,
    theta: float,
    roller_radius: float = 0.0,
) -> float:
    """Pressure angle (rad) of a radial roller / knife follower; keep it
    below ~30 deg for translating followers."""
    s, ds, _ = program.evaluate(theta)
    return math.atan2(abs(ds), base_radius + roller_radius + s)


# --------------------------------------------------------------------------- #
# Geneva drive
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class GenevaGeometry:
    """External Geneva drive sized from the slot count and centre distance.

    ``crank_radius`` (driver pin circle) = ``c * sin(pi / n)``;
    ``wheel_radius`` = ``c * cos(pi / n)`` (to the slot mouths);
    ``drive_angle`` = crank rotation with the pin engaged = ``pi - 2 pi / n``.
    """

    slots: int
    center_distance: float
    crank_radius: float
    wheel_radius: float
    drive_angle: float
    dwell_angle: float
    slot_depth: float

    @property
    def index_angle(self) -> float:
        return TAU / self.slots


def geneva_geometry(
    slots: int, center_distance: float, pin_diameter: float = 0.0
) -> GenevaGeometry:
    """Sizes of an external Geneva drive (``slots`` >= 3)."""
    n = int(slots)
    if n < 3:
        raise MechanismError(f"a Geneva wheel needs at least 3 slots (got {slots})")
    c = float(center_distance)
    if not c > 0:
        raise MechanismError("Geneva centre distance must be > 0")
    a = c * math.sin(math.pi / n)
    rw = c * math.cos(math.pi / n)
    drive = math.pi - TAU / n
    # The pin centre comes as close as c - a to the wheel centre.
    depth = rw - (c - a) + pin_diameter / 2.0
    return GenevaGeometry(n, c, a, rw, drive, TAU - drive, depth)


def geneva_wheel_angle(slots: int, theta: float) -> float:
    """Wheel rotation (rad, cumulative, clockwise negative) for a driver
    angle ``theta`` (rad, counter-clockwise from the line of centres, the
    wheel on +X). The pin is engaged for ``|theta mod 2 pi| <= pi/2 - pi/n``;
    the wheel indexes ``-2 pi / n`` per driver turn and dwells otherwise.
    Zero at ``theta = 0`` (pin at the bottom of slot 0).
    """
    n = int(slots)
    if n < 3:
        raise MechanismError(f"a Geneva wheel needs at least 3 slots (got {slots})")
    beta = math.pi / 2 - math.pi / n
    k = math.floor((theta + math.pi) / TAU)
    local = theta - k * TAU  # in [-pi, pi)
    base = -TAU * k / n
    if abs(local) <= beta:
        # Wheel slot follows the pin: c = 1 / sin(pi/n) in crank units.
        ratio = 1.0 / math.sin(math.pi / n)
        psi = math.atan2(math.sin(local), math.cos(local) - ratio)
        rel = psi - math.pi if psi > 0 else psi + math.pi
        return base + rel
    return base + (-math.pi / n if local > 0 else math.pi / n)


# --------------------------------------------------------------------------- #
# Gear trains
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class PlanetaryCheck:
    """Tooth-count checks of a simple planetary set (ring fixed, sun in,
    carrier out unless stated)."""

    sun: int
    planet: int
    ring: int
    planets: int
    ratio: float  # sun turns per carrier turn (ring fixed)
    problems: Tuple[str, ...]

    @property
    def ok(self) -> bool:
        return not self.problems


def planetary_check(
    sun: int, planet: int, planets: int = 3, ring: Optional[int] = None
) -> PlanetaryCheck:
    """Check a planetary set: concentricity ``ring = sun + 2 planet``,
    equal-spacing assembly ``(sun + ring) / planets`` integer, neighbouring
    planets' tip circles clear (``(sun + planet) sin(pi/N) > planet + 2``),
    no undercut (>= 12 teeth on sun and planet)."""
    zs, zp, n = int(sun), int(planet), int(planets)
    zr = int(ring) if ring is not None else zs + 2 * zp
    problems: List[str] = []
    if zr != zs + 2 * zp:
        problems.append(
            f"ring {zr} != sun {zs} + 2 x planet {zp} = {zs + 2 * zp} "
            "(the planets would not be concentric)"
        )
    if n < 1:
        problems.append("need at least one planet")
    elif (zs + zr) % n:
        problems.append(
            f"(sun + ring) / planets = {zs + zr}/{n} is not an integer: "
            f"{n} equally spaced planets cannot all mesh; use a planet count "
            f"dividing {zs + zr}"
        )
    if n >= 2 and (zs + zp) * math.sin(math.pi / n) <= zp + 2:
        problems.append(
            f"{n} planets of {zp} teeth collide (centre spacing "
            f"{(zs + zp) * math.sin(math.pi / n):.2f} modules <= tip diameter "
            f"{zp + 2} modules); use fewer or smaller planets"
        )
    for name, z in (("sun", zs), ("planet", zp)):
        if z < 12:
            problems.append(f"{name} has {z} teeth: undercut below 12 (20 deg)")
    ratio = 1.0 + zr / zs if zs else float("inf")
    return PlanetaryCheck(zs, zp, zr, n, ratio, tuple(problems))


def compound_ratio(stages: Sequence[Tuple[int, int]]) -> float:
    """Overall ratio (input turns per output turn) of gear pairs
    ``[(driver_teeth, driven_teeth), ...]``."""
    ratio = 1.0
    for z1, z2 in stages:
        if z1 <= 0 or z2 <= 0:
            raise GearTrainError("tooth counts must be > 0")
        ratio *= z2 / z1
    return ratio


def worm_ratio(wheel_teeth: int, starts: int = 1) -> float:
    """Worm drive ratio: worm turns per wheel turn."""
    if wheel_teeth <= 0 or starts <= 0:
        raise GearTrainError("worm wheel teeth and starts must be > 0")
    return wheel_teeth / starts


# --------------------------------------------------------------------------- #
# Belts, screws, racks
# --------------------------------------------------------------------------- #


def belt_length(center_distance: float, d1: float, d2: float) -> float:
    """Exact pitch length of an open belt on two pulleys (pitch
    diameters): two straight spans of ``sqrt(c^2 - (r2 - r1)^2)`` plus the
    wrapped arcs ``r1 (pi - 2 b) + r2 (pi + 2 b)``, ``b = asin((r2 - r1) / c)``."""
    c = float(center_distance)
    if c <= (d1 + d2) / 2:
        raise MechanismError("pulleys overlap: centre distance <= (d1 + d2) / 2")
    r1, r2 = d1 / 2.0, d2 / 2.0
    b = math.asin((r2 - r1) / c)
    return (
        2 * math.sqrt(c * c - (r2 - r1) ** 2)
        + r1 * (math.pi - 2 * b)
        + r2 * (math.pi + 2 * b)
    )


def belt_center_distance(length: float, d1: float, d2: float) -> float:
    """Centre distance for an open belt of pitch ``length`` (inverse of
    :func:`belt_length`)."""
    b = length - math.pi * (d1 + d2) / 2
    disc = b * b - 2 * (d2 - d1) ** 2
    if b <= 0 or disc < 0:
        raise MechanismError(
            f"belt of {length:g} mm is too short for pulleys {d1:g} / {d2:g}"
        )
    c = (b + math.sqrt(disc)) / 4  # classic approximation, then exact:
    lo = max(abs(d2 - d1) / 2, (d1 + d2) / 2) + 1e-9
    if c > lo and belt_length(lo + 1e-9, d1, d2) < length:
        hi = c * 2 + 1.0
        for _ in range(100):
            mid = (lo + hi) / 2
            if belt_length(mid, d1, d2) < length:
                lo = mid
            else:
                hi = mid
        c = (lo + hi) / 2
    if c <= (d1 + d2) / 2:
        raise MechanismError(
            f"belt of {length:g} mm is too short: the pulleys would overlap"
        )
    return c


def timing_pulley_pitch_diameter(teeth: int, pitch: float = 2.0) -> float:
    """Pitch diameter of a timing pulley (GT2: ``pitch=2``)."""
    return teeth * pitch / math.pi


def lead_travel(angle: float, lead: float) -> float:
    """Nut travel (mm) for a screw rotation ``angle`` (rad) and ``lead``
    (mm per turn = pitch x starts)."""
    return angle / TAU * lead


def rack_travel(angle: float, pitch_radius: float) -> float:
    """Rack travel (mm) for a pinion rotation ``angle`` (rad)."""
    return angle * pitch_radius


# --------------------------------------------------------------------------- #
# Flexures, lifts
# --------------------------------------------------------------------------- #


def notch_hinge_stiffness(
    youngs_modulus: float, width: float, thickness: float, radius: float
) -> float:
    """Rotational stiffness (N·mm/rad) of a circular notch hinge
    (Paros-Weisbord, thin notch ``thickness << radius``):
    ``k = 2 E b t^2.5 / (9 pi sqrt(r))``. ``youngs_modulus`` in MPa."""
    return (
        2
        * youngs_modulus
        * width
        * thickness**2.5
        / (9 * math.pi * math.sqrt(radius))
    )


def parallel_flexure_stiffness(
    youngs_modulus: float, width: float, thickness: float, length: float, blades=2
) -> float:
    """Lateral stiffness (N/mm) of a parallel-blade flexure (blades clamped
    at both ends, guided motion): ``blades * 12 E I / L^3``."""
    inertia = width * thickness**3 / 12.0
    return blades * 12 * youngs_modulus * inertia / length**3


def scissor_lift_height(arm_length: float, angle: float, stages: int = 1) -> float:
    """Platform rise of a scissor lift: ``stages * arm * sin(angle)``."""
    return stages * arm_length * math.sin(angle)


# --------------------------------------------------------------------------- #
# Coupler curves, mechanical advantage, Watt linkage, worms, compound trains,
# ratchets
# --------------------------------------------------------------------------- #


def coupler_point_xy(
    pose: FourBarPose, point: Tuple[float, float]
) -> Tuple[float, float]:
    """World position of a coupler point given in the coupler frame (x along
    B -> C, y to its left)."""
    c, s = math.cos(pose.theta3), math.sin(pose.theta3)
    px, py = point
    return (pose.b[0] + px * c - py * s, pose.b[1] + px * s + py * c)


def fourbar_coupler_curve(
    ground: float,
    crank: float,
    coupler: float,
    rocker: float,
    point: Tuple[float, float],
    branch: Literal["open", "crossed"] = "open",
    samples: int = 72,
) -> List[Tuple[float, float, float]]:
    """Coupler curve ``[(crank_angle_rad, x, y), ...]`` sampled over the
    crank's reachable range (a full turn for a turning crank, else the upper
    range of :func:`fourbar_input_range`, ends included)."""
    if samples < 2:
        raise MechanismError("coupler curve needs at least 2 samples")
    rng = fourbar_input_range(ground, crank, coupler, rocker)
    if rng is None:
        angles = [TAU * i / samples for i in range(samples)]
    else:
        lo, hi = rng
        eps = 1e-7 * (hi - lo)
        angles = [
            lo + eps + (hi - lo - 2 * eps) * i / (samples - 1) for i in range(samples)
        ]
    out = []
    for a in angles:
        pose = fourbar_pose(ground, crank, coupler, rocker, a, branch)
        x, y = coupler_point_xy(pose, point)
        out.append((a, x, y))
    return out


def fourbar_velocity_ratio(pose: FourBarPose, crank: float, rocker: float) -> float:
    """Output / input angular velocity ``w4 / w2`` at a pose; its inverse is
    the torque (mechanical) advantage. Zero at a toggle (crank and coupler in
    line): the output locks while the input can still move."""
    den = rocker * math.sin(pose.theta4 - pose.theta3)
    if abs(den) < 1e-12:
        raise LinkageLockError("output dead point: coupler and rocker in line")
    return crank * math.sin(pose.theta2 - pose.theta3) / den


def watt_linkage(rocker: float, coupler: float) -> Dict[str, float]:
    """Four-bar lengths of a symmetric Watt straight-line linkage (two equal
    rockers pointing opposite ways; the coupler midpoint runs nearly
    straight) and the crank angle of its mid pose."""
    r, c = float(rocker), float(coupler)
    return {
        "ground": math.hypot(2 * r, c),
        "crank": r,
        "coupler": c,
        "rocker": r,
        "crank_angle_deg": -math.degrees(math.atan2(c, 2 * r)),
        "coupler_point": c / 2,
    }


@dataclass(frozen=True)
class WormGeometry:
    """Worm / worm-wheel sizes (axial module ``module``)."""

    module: float
    starts: int
    wheel_teeth: int
    worm_pitch_diameter: float
    wheel_pitch_diameter: float
    center_distance: float
    lead: float
    lead_angle: float  # rad
    ratio: float

    def self_locking(self, friction: float = 0.08) -> bool:
        """True when the wheel cannot back-drive the worm
        (``tan(lead angle) < friction``)."""
        return math.tan(self.lead_angle) < friction

    def efficiency(self, friction: float = 0.08) -> float:
        """Forward efficiency (worm driving), 20 deg normal pressure angle."""
        lam = self.lead_angle
        cos_pa = math.cos(math.radians(20.0))
        return (cos_pa - friction * math.tan(lam)) / (cos_pa + friction / math.tan(lam))


def worm_geometry(
    module: float, starts: int, wheel_teeth: int, worm_diameter: float
) -> WormGeometry:
    """Sizes of a cylindrical worm drive (worm pitch diameter
    ``worm_diameter``)."""
    m, z1, z2, d1 = float(module), int(starts), int(wheel_teeth), float(worm_diameter)
    if z1 < 1 or z2 < 10:
        raise GearTrainError("a worm needs >= 1 start and the wheel >= 10 teeth")
    if d1 <= 2.5 * m:
        raise GearTrainError(f"worm diameter {d1:g} too small for module {m:g}")
    d2 = m * z2
    lead = math.pi * m * z1
    return WormGeometry(
        m,
        z1,
        z2,
        d1,
        d2,
        (d1 + d2) / 2,
        lead,
        math.atan(lead / (math.pi * d1)),
        z2 / z1,
    )


def compound_layout_check(
    module: float, stages: Sequence[Tuple[int, int]], shaft_diameter: float
) -> List[str]:
    """Problems of an inline compound train (``[(driver, driven), ...]``,
    shafts on one line, stage k on layer k): every gear must fit its shaft
    and clear the neighbouring shafts it overlaps."""
    m, ds = float(module), float(shaft_diameter)
    problems: List[str] = []
    xs = [0.0]
    for z1, z2 in stages:
        xs.append(xs[-1] + m * (z1 + z2) / 2)
    for k, (z1, z2) in enumerate(stages):
        for name, z in (("driver", z1), ("driven", z2)):
            if m * z / 2 - 1.25 * m <= ds / 2 + 0.5:
                problems.append(
                    f"stage {k + 1} {name} ({z} teeth) too small for the "
                    f"{ds:g} mm shaft"
                )
        if k + 2 < len(xs):
            gap = xs[k + 2] - xs[k + 1]
            if m * (z2 + 2) / 2 >= gap - ds / 2 - 0.5:
                problems.append(
                    f"stage {k + 1} driven gear ({z2} teeth) hits shaft {k + 3}: "
                    "make the next stage larger"
                )
        if k >= 1:
            gap = xs[k] - xs[k - 1]
            if m * (z1 + 2) / 2 >= gap - ds / 2 - 0.5:
                problems.append(
                    f"stage {k + 1} driver gear ({z1} teeth) hits shaft {k}: "
                    "make the previous stage larger"
                )
    return problems


def ratchet_outline_radius(
    phi: float, teeth: int, tip_radius: float, root_radius: float
) -> float:
    """Sawtooth ratchet radius at wheel-frame angle ``phi``: from each tooth
    face (``phi = 2 pi k / n``) the radius falls from tip to root across one
    pitch, then the next radial face climbs straight back. The wheel turns
    freely counter-clockwise under a pawl and locks clockwise."""
    pitch = TAU / int(teeth)
    frac = (phi % pitch) / pitch
    return tip_radius - (tip_radius - root_radius) * frac


def ratchet_pawl_angle(
    wheel_angle: float,
    teeth: int,
    tip_radius: float,
    root_radius: float,
    pivot: Tuple[float, float],
    pawl_length: float,
    search: Tuple[float, float],
) -> float:
    """Absolute pawl angle (rad) at which the pawl tip (``pawl_length`` from
    ``pivot``) rests on the wheel turned by ``wheel_angle``. ``search`` =
    (an angle with the tip off the wheel, one with it inside the wheel)."""

    def depth(psi: float) -> float:
        tx = pivot[0] + pawl_length * math.cos(psi)
        ty = pivot[1] + pawl_length * math.sin(psi)
        phi = math.atan2(ty, tx) - wheel_angle
        return math.hypot(tx, ty) - ratchet_outline_radius(
            phi, teeth, tip_radius, root_radius
        )

    a, b = search
    if depth(a) <= 0 or depth(b) >= 0:
        raise MechanismError("pawl search range does not bracket the wheel rim")
    steps = 400
    prev = a
    for i in range(1, steps + 1):  # first rim crossing from outside
        cur = a + (b - a) * i / steps
        if depth(cur) <= 0:
            lo, hi = prev, cur
            for _ in range(60):
                mid = (lo + hi) / 2
                if depth(mid) > 0:
                    lo = mid
                else:
                    hi = mid
            return (lo + hi) / 2
        prev = cur
    return b  # pragma: no cover
