"""Wheels for gear motors, omni / mecanum rollers, and ball casters.

Wheel frame: axis on +Z, inner (motor-side) face on ``z = 0``, outer face on
``z = width``. ``bore`` -> ``WheelBore(shaft)`` at the hub's inner face (+Z
down, toward the motor): it spins on a ``MotorShaft`` (revolute).

Caster frame: mounting flange top on ``z = 0`` (``top`` PlaneFace, +Z up,
screws under a deck), the ball's lowest point at ``z = -height`` (``floor``
anchor, +Z down).
"""

from __future__ import annotations

import math
from typing import ClassVar, Dict, Literal

from cadbuildr.foundation import (
    Axis,
    Circle,
    Extrusion,
    Lathe,
    Line,
    Part,
    PlaneFactory,
    Point,
    Polygon,
    Sketch,
    Sphere,
    make_anchor,
)
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import cylinder_z, d_profile_points, hole_z, polygon_z, rounded_box
from .interfaces import WheelBore

__all__ = [
    "CASTER_BALLS",
    "CasterBall",
    "MecanumWheel",
    "OmniWheel",
    "ROLLER_WHEELS",
    "RollerError",
    "WHEELS",
    "Wheel",
    "roller_envelope",
    "roller_radius",
]

RUBBER = "#262628"
STEEL = "#cfd3d8"
HUB_YELLOW = "#f5c518"

# d x w tyre, the motor shaft (D profile: shaft_d round, flat_d across the
# flat), hub boss, bore depth, tread lugs (count, groove depth).
# Sources: TT wheel listings (66 x 26-27 mm, D 5.3 / 3.6 bore for the TT
# 5.4 / 3.7 shaft), Pololu 34x7 and 42x19 wheels for 3 mm D shafts.
# Estimated: hub boss diameters, bore depths, rim / web thickness, lug count
# and groove depth, spoke width.
WHEELS: Dict[str, Dict] = {
    "TT 65x26": dict(
        d=65.0,
        w=26.0,
        shaft="TT-D5.4",
        shaft_d=5.4,
        flat_d=3.7,
        hub_d=11.0,
        bore=8.0,
        lugs=36,
        groove=1.2,
    ),
    "N20 34x7": dict(
        d=34.0,
        w=7.0,
        shaft="N20-D3",
        shaft_d=3.0,
        flat_d=2.5,
        hub_d=7.0,
        bore=6.0,
        lugs=28,
        groove=0.8,
    ),
    "N20 43x19": dict(
        d=43.0,
        w=19.0,
        shaft="N20-D3",
        shaft_d=3.0,
        flat_d=2.5,
        hub_d=8.0,
        bore=7.0,
        lugs=30,
        groove=1.0,
    ),
}


def _sector(cx, cy, r0, r1, a0, a1, n=8):
    """Closed annular sector between radii r0 < r1 and angles a0 < a1 (rad)."""
    outer = [
        (
            cx + r1 * math.cos(a0 + (a1 - a0) * i / n),
            cy + r1 * math.sin(a0 + (a1 - a0) * i / n),
        )
        for i in range(n + 1)
    ]
    inner = [
        (
            cx + r0 * math.cos(a1 - (a1 - a0) * i / n),
            cy + r0 * math.sin(a1 - (a1 - a0) * i / n),
        )
        for i in range(n + 1)
    ]
    return outer + inner


def _tread_points(d: float, lugs: int, groove: float, land: float = 0.6) -> list:
    """Tyre outline with ``lugs`` transverse grooves ``groove`` deep; each
    lug covers ``land`` of its pitch."""
    R, Rg = d / 2.0, d / 2.0 - groove
    pts = []
    pitch = 2 * math.pi / lugs
    for k in range(lugs):
        a = k * pitch
        for frac, r in ((0.0, Rg), (0.08, R), (land - 0.08, R), (land, Rg)):
            t = a + frac * pitch
            pts.append((r * math.cos(t), r * math.sin(t)))
    return pts


def _hub(part, w: Dict, width: float, spokes: int, rim_d: float) -> None:
    """Rim ring, spoked web, hub boss and the D bore (shared by every wheel)."""
    rim_wall = 1.6
    cylinder_z(part, 0.0, 0.0, rim_d, 0.0, width)
    hole_z(part, 0.0, 0.0, rim_d - 2 * rim_wall, 0.0, width)
    web_z = (width / 2.0 - 1.25, width / 2.0 + 1.25)
    cylinder_z(part, 0.0, 0.0, rim_d - 2 * rim_wall + 0.2, *web_z)
    # spoke windows: annular sectors between the boss and the rim
    r0 = w["hub_d"] / 2.0 + 1.5
    r1 = rim_d / 2.0 - rim_wall - 1.5
    if r1 - r0 > 2.0 and spokes >= 3:
        spoke = max(2.0, 0.12 * (r1 + r0))  # spoke width at mid radius (mm)
        half_gap = math.pi / spokes - spoke / (r0 + r1)
        for k in range(spokes):
            c = 2 * math.pi * k / spokes + math.pi / spokes
            polygon_z(
                part,
                _sector(0.0, 0.0, r0, r1, c - half_gap, c + half_gap),
                web_z[0] - 0.01,
                web_z[1] + 0.01,
                cut=True,
            )
    boss_top = min(width, web_z[1] + 3.0)
    cylinder_z(part, 0.0, 0.0, w["hub_d"], 0.0, boss_top)
    # D bore, 0.05 mm clearance on the motor's D shaft
    pts = d_profile_points(0.0, 0.0, w["shaft_d"] + 0.1, w["flat_d"] + 0.1)
    polygon_z(part, pts, -0.01, w["bore"], cut=True)


@part(category="Wheels", name="Gear-motor wheel")
class Wheel(Part):
    """Rubber-tyred wheel with a D bore for a TT or N20 gear motor: lugged
    tread with rounded shoulders, a rim ring, a spoked web and a hub boss.

    Estimated: see ``WHEELS`` (boss, rim and web thickness, lug pattern).

    Args:
        model: wheel size and the shaft it fits (``WHEELS``).
        spokes: number of spokes in the web.
    """

    TABLE: ClassVar[Dict] = WHEELS

    def __init__(
        self,
        model: OneOf[WHEELS] = "TT 65x26",
        spokes: Num(min=3, max=12, step=1, unit=None, integer=True) = 6,
    ):
        if model not in self.TABLE:
            raise KeyError(f"Unknown wheel {model!r}; known: {sorted(self.TABLE)}")
        w = self.TABLE[model]
        d, width = w["d"], w["w"]
        tyre_t = max(2.5, d * 0.1)
        sh = min(1.2, width * 0.1)  # shoulder round-off
        # tread across the middle, stepped shoulders on both sides
        polygon_z(self, _tread_points(d, int(w["lugs"]), w["groove"]), sh, width - sh)
        cylinder_z(self, 0.0, 0.0, d - 2 * w["groove"] - 0.4, 0.0, width)
        rim_d = d - 2 * tyre_t
        hole_z(self, 0.0, 0.0, rim_d, 0.0, width)
        _hub(self, w, width, int(spokes), rim_d)
        self.paint(RUBBER)
        self.model, self.diameter, self.width = model, d, width
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        bore = self.add_anchor(make_anchor("bore", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(WheelBore(shaft=w["shaft"]), bore)
        self.add_anchor(make_anchor("outer", (0.0, 0.0, width)))


# Roller wheels need room for rollers + axle posts across the width.
ROLLER_WHEELS: Dict[str, Dict] = {k: v for k, v in WHEELS.items() if v["w"] >= 15.0}


class RollerError(ValueError):
    """Rollers that cannot cover the rim inside the wheel width."""


def roller_radius(s: float, R: float, rc: float, helix_deg: float) -> float:
    """Roller radius at ``s`` along its axis so the roller touches the wheel
    cylinder of radius ``R`` there.

    The axis point sits ``D = hypot(rc, s cos(helix))`` from the wheel axis;
    the roller cross-section (a circle square to the roller axis) reaches
    ``D + rho * sqrt(1 - (s cos^2(helix) / D)^2)`` radially — the wheel
    cylinder seen along the tilted roller axis — so ``rho`` is solved from
    that being ``R`` (first order in the section tilt).
    """
    c2 = math.cos(math.radians(helix_deg)) ** 2
    D = math.hypot(rc, s * math.sqrt(c2))
    k = math.sqrt(max(1e-9, 1.0 - (s * c2 / D) ** 2))
    return (R - D) / k


def roller_envelope(
    s: float, R: float, rc: float, helix_deg: float, samples: int = 360
) -> float:
    """Largest distance from the wheel axis of the roller section at ``s``
    (sampled numerically), to check :func:`roller_radius` against ``R``."""
    h = math.radians(helix_deg)
    axis = (0.0, math.cos(h), math.sin(h))  # (radial, tangent, wheel-axis) frame
    P = (rc, s * math.cos(h), s * math.sin(h))
    rho = roller_radius(s, R, rc, helix_deg)
    u = (1.0, 0.0, 0.0)  # radial is square to the axis direction (0, cos, sin)
    v = (0.0, -math.sin(h), math.cos(h))
    best = 0.0
    for i in range(samples):
        t = 2 * math.pi * i / samples
        q = [P[j] + rho * (math.cos(t) * u[j] + math.sin(t) * v[j]) for j in range(3)]
        best = max(best, math.hypot(q[0], q[1]))
    del axis
    return best


def _roller_plane(part, a: float, rc: float):
    """Sketch plane through a roller centre: local x = rim tangent at angle
    ``a``, local y = wheel axis, normal = radial (outward)."""
    pf = PlaneFactory()
    base = pf.get_angle_plane_from_axis(part.xz(), [0.0, 1.0, 0.0], a + math.pi / 2)
    return pf.get_parallel_plane(base, rc)


def _rollers(
    part,
    d: float,
    n: int,
    roller_d: float,
    helix: float,
    zc: float,
    length: float,
    axle_d: float,
    hub_r: float,
    phase: float = 0.0,
):
    """``n`` rollers at height ``zc``: each a hollow solid of revolution on
    its own axle pin (``axle_d``), the pin's two ends carried by radial posts
    down to the hub rim (``hub_r``). The roller has 0.2 mm radial clearance on
    the pin and 0.3 mm end gap to the posts, so it is a separate body."""
    R = d / 2.0
    rc = R - roller_d / 2.0
    h = math.radians(helix)
    ux, uy = math.cos(h), math.sin(h)  # roller axis in the local plane
    px, py = -uy, ux
    bore = axle_d / 2.0 + 0.2
    end = length / 2.0
    if roller_radius(end, R, rc, helix) <= bore + 0.5:
        raise RollerError(
            f"rollers {length:.1f} mm long are too thin at the ends for a "
            f"{axle_d} mm axle (use more rollers or a smaller helix)"
        )
    post_d = axle_d + 1.6
    for k in range(n):
        a = 2 * math.pi * k / n + phase
        sk = Sketch(_roller_plane(part, a, rc))
        m = 14
        outer = []
        for i in range(m + 1):
            t = -end + 2 * end * i / m
            rr = roller_radius(t, R, rc, helix)
            outer.append((t * ux + rr * px, zc + t * uy + rr * py))
        inner = [(t * ux + bore * px, zc + t * uy + bore * py) for t in (end, -end)]
        part.add_operation(
            Lathe(
                Polygon.from_points(sk, outer + inner),
                Axis(
                    Line(
                        Point(sk, -end * ux, zc - end * uy),
                        Point(sk, end * ux, zc + end * uy),
                    )
                ),
            )
        )
        # axle pin, end to end through the roller and both posts
        pin_end = end + 0.3 + post_d / 2.0
        pin = [
            (t * ux + axle_d / 2.0 * px, zc + t * uy + axle_d / 2.0 * py)
            for t in (-pin_end, pin_end)
        ]
        pin += [(pin_end * ux, zc + pin_end * uy), (-pin_end * ux, zc - pin_end * uy)]
        sk2 = Sketch(_roller_plane(part, a, rc))
        part.add_operation(
            Lathe(
                Polygon.from_points(sk2, pin),
                Axis(
                    Line(
                        Point(sk2, -pin_end * ux, zc - pin_end * uy),
                        Point(sk2, pin_end * ux, zc + pin_end * uy),
                    )
                ),
            )
        )
        # radial posts: from the hub rim (radius hub_r) up to the pin ends
        for sgn in (-1.0, 1.0):
            t = sgn * (end + 0.3 + post_d / 2.0)
            sk3 = Sketch(_roller_plane(part, a, rc))
            part.add_operation(
                Extrusion(
                    Circle(Point(sk3, t * ux, zc + t * uy), post_d / 2.0),
                    end=-(rc - hub_r) - 0.5,
                    start=0.0,
                )
            )


def _coverage_length(d: float, n: int, helix: float, rows: int, width: float) -> float:
    """Roller length so the rollers' projection on the rim covers it (with
    10 % overlap; with two rows each row covers its half-pitch plus overlap)."""
    pitch = 2 * math.pi * (d / 2.0) / n
    h = math.radians(helix)
    need = pitch * (1.1 if rows == 1 else 0.6) / max(abs(math.cos(h)), 1e-6)
    return need


@part(category="Wheels", name="Omni wheel")
class OmniWheel(Part):
    """Omni wheel: two staggered rows of free rollers tangent to the rim, each
    on an axle pin held by posts from the hub, on the gear-motor D bore.

    Roller profile: the wheel cylinder seen along the roller axis
    (:func:`roller_radius`), so the rolling envelope is the wheel diameter;
    the two rows, half a pitch apart, overlap in projection (one roller is
    always in contact).

    Estimated: roller diameter (16 % of the wheel), axle 2 mm, posts, row
    spacing, the hub.

    Args:
        model: hub / bore size (``WHEELS`` row the hub follows).
        rollers: rollers per row.
        rows: 1 or 2 staggered rows.
    """

    def __init__(
        self,
        model: OneOf[ROLLER_WHEELS] = "TT 65x26",
        rollers: Num(min=4, max=16, step=1, unit=None, integer=True) = 6,
        rows: Literal[1, 2] = 2,
    ):
        if model not in ROLLER_WHEELS:
            raise RollerError(
                f"{model!r} is too narrow for rollers; one of {sorted(ROLLER_WHEELS)}"
            )
        w = ROLLER_WHEELS[model]
        d, width = w["d"], w["w"]
        n, rows = int(rollers), int(rows)
        if rows not in (1, 2):
            raise ValueError(f"rows must be 1 or 2, got {rows}")
        roller_d = d * 0.16
        axle = 2.0 if d > 40 else 1.2
        length = _coverage_length(d, n, 0.0, rows, width)
        hub_r = d / 2.0 - roller_d - 1.0
        if rows == 1:
            row_z = [width / 2.0]
        else:
            row_z = [width * 0.27, width * 0.73]
            if row_z[1] - row_z[0] < roller_d + 0.6:
                raise RollerError(
                    f"{model}: {width} mm is too narrow for two rows of {roller_d:.1f} mm rollers"
                )
        for i, zc in enumerate(row_z):
            _rollers(
                self,
                d,
                n,
                roller_d,
                0.0,
                zc,
                length,
                axle,
                hub_r,
                phase=i * math.pi / n,
            )
        _hub(self, w, width, 5, 2 * hub_r)
        self.paint(STEEL)
        self.model, self.diameter, self.width, self.rows = model, d, width, rows
        self.roller_length = length
        bore = self.add_anchor(make_anchor("bore", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(WheelBore(shaft=w["shaft"]), bore)


@part(category="Wheels", name="Mecanum wheel")
class MecanumWheel(Part):
    """Mecanum wheel: rollers turned 45 deg (left or right hand), each on an
    axle pin held by posts from the hub, on the gear-motor D bore.

    Roller profile: the wheel cylinder seen along the tilted roller axis
    (:func:`roller_radius`), so the envelope is the wheel diameter; roller
    length makes the projections overlap by 10 % (no gap around the rim).

    Estimated: roller diameter (18 % of the wheel), axle 2 mm, posts, the hub.

    Args:
        model: hub / bore size (``WHEELS`` row the hub follows).
        hand: roller helix hand (a mecanum car uses two of each, crosswise).
        rollers: number of rollers.
    """

    def __init__(
        self,
        model: OneOf[ROLLER_WHEELS] = "TT 65x26",
        hand: Literal["left", "right"] = "left",
        rollers: Num(min=6, max=20, step=1, unit=None, integer=True) = 12,
    ):
        if hand not in ("left", "right"):
            raise ValueError(f"mecanum hand must be 'left' or 'right', got {hand!r}")
        if model not in ROLLER_WHEELS:
            raise RollerError(
                f"{model!r} is too narrow for rollers; one of {sorted(ROLLER_WHEELS)}"
            )
        w = ROLLER_WHEELS[model]
        d, width = w["d"], w["w"]
        n = int(rollers)
        roller_d = d * 0.18
        helix = 45.0 if hand == "left" else -45.0
        length = _coverage_length(d, n, helix, 1, width)
        post_d = (2.0 if d > 40 else 1.2) + 1.6
        if (length + post_d + 0.6) * math.sin(math.radians(45.0)) > width:
            raise RollerError(
                f"{n} rollers at 45 deg need {length:.1f} mm rollers: wider than the "
                f"{width} mm wheel; use more rollers"
            )
        hub_r = d / 2.0 - roller_d - 1.0
        _rollers(
            self,
            d,
            n,
            roller_d,
            helix,
            width / 2.0,
            length,
            2.0 if d > 40 else 1.2,
            hub_r,
        )
        _hub(self, w, width, 5, 2 * hub_r)
        self.paint("#8a8f98" if hand == "left" else "#5b616b")
        self.model, self.hand, self.diameter, self.width = model, hand, d, width
        self.roller_length = length
        bore = self.add_anchor(make_anchor("bore", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(WheelBore(shaft=w["shaft"]), bore)


CASTER_BALLS: Dict[str, Dict] = {
    "3/8 in": dict(ball_d=9.525, pitch=20.0),
    "1/2 in": dict(ball_d=12.7, pitch=24.0),
    "3/4 in": dict(ball_d=19.05, pitch=30.0),
}


@part(category="Wheels", name="Ball caster")
class CasterBall(Part):
    """Ball caster: flange with two M3 holes, housing and a steel ball.

    Source: Pololu-style ball casters (3/8, 1/2, 3/4 in balls).
    Estimated: flange, housing diameter and hole pitch per size.

    Args:
        ball: ball size (``CASTER_BALLS``).
        height: flange top to the floor, spacers included (0 = ball + 4 mm).
    """

    TABLE: ClassVar[Dict] = CASTER_BALLS

    def __init__(
        self,
        ball: OneOf[CASTER_BALLS] = "3/8 in",
        height: Num(min=0, max=60, step=0.25) = 0,
    ):
        if ball not in self.TABLE:
            raise KeyError(f"Unknown caster ball {ball!r}; known: {sorted(self.TABLE)}")
        b = self.TABLE[ball]
        bd = b["ball_d"]
        H = float(height) or round(bd + 4.0, 2)
        if H < bd + 2.0:
            raise ValueError(
                f"caster height {H} too short for a {ball} ball (min {bd + 2.0:.2f})"
            )
        p = b["pitch"]
        rounded_box(self, 0.0, 0.0, p + 8.0, 10.0, 4.0, -2.0, 0.0)
        for x in (-p / 2.0, p / 2.0):
            hole_z(self, x, 0.0, 3.2, -2.0, 0.0)
        cylinder_z(self, 0.0, 0.0, bd + 3.0, -H + bd * 0.45, -1.99)
        center = -H + bd / 2.0
        plane = self.xy().get_parallel_plane(distance=center, name="ball_plane")
        self.add_operation(Sphere(Point(Sketch(plane), 0.0, 0.0), bd / 2.0))
        self.paint(STEEL)
        self.ball, self.height = ball, H
        top = self.add_anchor(make_anchor("top", (0.0, 0.0, 0.0)))
        self.add_interface(PlaneFace(name="caster"), top)
        self.add_anchor(make_anchor("floor", (0.0, 0.0, -H), z_down=True))
        for i, x in enumerate((-p / 2.0, p / 2.0), start=1):
            self.add_anchor(make_anchor(f"mount_{i}", (x, 0.0, -2.0), z_down=True))
