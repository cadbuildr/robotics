"""Small sketch/extrude helpers shared by the robotics parts (millimetres).

Every helper adds operations to ``part`` in the part frame. Sketches on the
``xy`` plane extrude along +Z; ``xz`` / ``yz`` sketches are used with
symmetric ``start``/``end`` bounds only, so their normal sign never matters.
"""

from __future__ import annotations

import math
from typing import Sequence, Tuple

import numpy as np

from cadbuildr.foundation import (
    Circle,
    Extrusion,
    Point,
    Polygon,
    Rectangle,
    RectangleRounded,
    Sketch,
)

__all__ = [
    "box",
    "rounded_box",
    "cylinder_z",
    "hole_z",
    "slot_z",
    "polygon_z",
    "capsule_points",
    "aabb",
    "d_profile_points",
    "spline_points",
]


def _plane(part, plane: str):
    return {"xy": part.xy, "xz": part.xz, "yz": part.yz}[plane]()


def box(
    part,
    cx: float,
    cy: float,
    w: float,
    h: float,
    z0: float,
    z1: float,
    *,
    cut: bool = False,
    plane: str = "xy",
):
    """Rectangle ``w`` x ``h`` centred at (cx, cy) on ``plane``, extruded from
    ``z0`` to ``z1`` along the plane normal."""
    s = Sketch(_plane(part, plane))
    r = Rectangle.from_center_and_sides(Point(s, cx, cy), w, h)
    part.add_operation(Extrusion(r, end=float(z1), start=float(z0), cut=cut))


def rounded_box(
    part,
    cx: float,
    cy: float,
    w: float,
    h: float,
    radius: float,
    z0: float,
    z1: float,
    *,
    cut: bool = False,
    plane: str = "xy",
):
    """Rounded rectangle, as :func:`box`."""
    radius = max(0.05, min(radius, w / 2.0 - 0.05, h / 2.0 - 0.05))
    s = Sketch(_plane(part, plane))
    r = RectangleRounded(Point(s, cx, cy), w, h, radius)
    part.add_operation(Extrusion(r, end=float(z1), start=float(z0), cut=cut))


def cylinder_z(
    part,
    cx: float,
    cy: float,
    d: float,
    z0: float,
    z1: float,
    *,
    cut: bool = False,
    plane: str = "xy",
):
    """Circle of diameter ``d`` at (cx, cy) extruded from ``z0`` to ``z1``."""
    s = Sketch(_plane(part, plane))
    part.add_operation(
        Extrusion(
            Circle(Point(s, cx, cy), d / 2.0), end=float(z1), start=float(z0), cut=cut
        )
    )


def hole_z(part, cx, cy, d, z0, z1, *, plane: str = "xy"):
    """A round through cut (see :func:`cylinder_z`)."""
    cylinder_z(part, cx, cy, d, z0 - 0.01, z1 + 0.01, cut=True, plane=plane)


def capsule_points(ax, ay, bx, by, w, n: int = 10) -> list:
    """Outline of a stadium (capsule) of width ``w`` between two centres."""
    dx, dy = bx - ax, by - ay
    ang = math.atan2(dy, dx)
    r = w / 2.0
    pts = []
    for i in range(n + 1):  # half circle around b
        t = ang - math.pi / 2 + math.pi * i / n
        pts.append((bx + r * math.cos(t), by + r * math.sin(t)))
    for i in range(n + 1):  # half circle around a
        t = ang + math.pi / 2 + math.pi * i / n
        pts.append((ax + r * math.cos(t), ay + r * math.sin(t)))
    return pts


def polygon_z(
    part,
    points: Sequence[Tuple[float, float]],
    z0: float,
    z1: float,
    *,
    cut: bool = False,
    plane: str = "xy",
):
    """Closed polygon extruded from ``z0`` to ``z1``."""
    s = Sketch(_plane(part, plane))
    part.add_operation(
        Extrusion(
            Polygon.from_points(s, [tuple(map(float, p)) for p in points]),
            end=float(z1),
            start=float(z0),
            cut=cut,
        )
    )


def slot_z(part, ax, ay, bx, by, w, z0, z1, *, cut: bool = True, plane="xy"):
    """A stadium slot (or bar when ``cut=False``) between two centres."""
    if math.hypot(bx - ax, by - ay) < 1e-6:
        cylinder_z(part, ax, ay, w, z0, z1, cut=cut, plane=plane)
        return
    polygon_z(part, capsule_points(ax, ay, bx, by, w), z0, z1, cut=cut, plane=plane)


def aabb(part) -> Tuple[np.ndarray, np.ndarray]:
    """Axis-aligned bounds of a part's solid (union of the estimated boxes,
    cuts ignored), in the part frame. Used by tests and size checks."""
    from cadbuildr.foundation.interference import estimate_part_extents

    ext = estimate_part_extents(part)
    if not ext.boxes:
        raise ValueError(f"{type(part).__name__}: no bounded solid")
    lo = np.full(3, np.inf)
    hi = np.full(3, -np.inf)
    for b in ext.boxes:
        corner = np.abs(b.axes) @ b.half
        lo = np.minimum(lo, b.center - corner)
        hi = np.maximum(hi, b.center + corner)
    return lo, hi


def spline_points(
    cx: float, cy: float, teeth: int, d_major: float, d_minor: float
) -> list:
    """Closed outline of a serrated (triangular-tooth) servo spline: ``teeth``
    crests on ``d_major``, roots on ``d_minor``, a crest on +X."""
    if teeth < 6 or d_minor >= d_major:
        raise ValueError(f"bad spline: {teeth} teeth, {d_major} / {d_minor}")
    pts = []
    for k in range(2 * teeth):
        r = (d_major if k % 2 == 0 else d_minor) / 2.0
        a = math.pi * k / teeth
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def spline_bore(part, cx, cy, sp: dict, z0: float, z1: float, clearance: float = 0.05):
    """Cut the serrated female spline of ``sp`` (a :data:`~.servos.SPLINES`
    row) from ``z0`` to ``z1`` — the horn / printed-adapter bore."""
    pts = spline_points(
        cx,
        cy,
        int(sp["teeth"]),
        sp["shaft_d"] + 2 * clearance,
        sp["root_d"] + 2 * clearance,
    )
    polygon_z(part, pts, z0 - 0.01, z1 + 0.01, cut=True)


def d_profile_points(cx: float, cy: float, d: float, flat: float, n: int = 28) -> list:
    """Closed outline of a D shaft / bore: circle ``d`` with one flat, ``flat``
    across from the flat to the opposite side; the flat faces +X."""
    r = d / 2.0
    if not (0.0 < flat < d):
        raise ValueError(f"D profile: flat {flat} must be between 0 and d={d}")
    xf = flat - r  # flat line x (from the centre)
    a0 = math.acos(xf / r)
    pts = []
    for i in range(n + 1):
        a = a0 + (2 * math.pi - 2 * a0) * i / n
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts
