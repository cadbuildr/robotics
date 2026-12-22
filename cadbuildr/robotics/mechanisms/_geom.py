"""Geometry helpers for the suspension parts: sketches on anchor planes
registered on the part (a free sketch plane renders on XY in the Prototype
viewer), round tubes, discs, revolved rings and named plane faces.

The same helpers as ``cadbuildr.cycles._geom``, kept here so robotics does
not depend on cadbuildr-cycles.
"""

from __future__ import annotations

from typing import Sequence, Tuple

import numpy as np

from cadbuildr.foundation import (
    Axis,
    Circle,
    Extrusion,
    Lathe,
    Line,
    Part,
    Point,
    Polygon,
    Sketch,
    anchor_plane,
    make_anchor,
)
from cadbuildr.foundation.interfaces import PlaneFace


def _frame_for(z: np.ndarray) -> np.ndarray:
    """A unit x axis perpendicular to ``z``."""
    ref = np.array([0.0, 0.0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(ref, z)
    return x / np.linalg.norm(x)


def sketch_at(part: Part, origin, z_axis, x_axis=None) -> Sketch:
    """A sketch on an anchor plane registered on ``part``."""
    z = np.asarray(z_axis, dtype=float)
    z = z / np.linalg.norm(z)
    x = _frame_for(z) if x_axis is None else np.asarray(x_axis, dtype=float)
    a = part.add_anchor(
        make_anchor(
            f"_sk{len(part.anchors)}",
            [float(v) for v in origin],
            z_axis=[float(v) for v in z],
            x_axis=[float(v) for v in x],
        )
    )
    return Sketch(anchor_plane(a))


def tube(part: Part, p0, p1, d: float, wall: float = 0.0) -> float:
    """A round tube (solid when ``wall`` is 0) from ``p0`` to ``p1``."""
    p0, p1 = np.asarray(p0, dtype=float), np.asarray(p1, dtype=float)
    L = float(np.linalg.norm(p1 - p0))
    s = sketch_at(part, p0, p1 - p0)
    part.add_operation(Extrusion(Circle(Point(s, 0.0, 0.0), d / 2.0), L))
    if wall:
        part.add_operation(
            Extrusion(
                Circle(Point(s, 0.0, 0.0), d / 2.0 - wall), L + 1.0, -1.0, cut=True
            )
        )
    return L


def disc(part: Part, z0: float, z1: float, r: float, cut: bool = False, cx=0.0, cy=0.0):
    s = Sketch(part.xy())
    part.add_operation(
        Extrusion(Circle(Point(s, cx, cy), r), float(z1), float(z0), cut=cut)
    )


def ring_xz(part: Part, pts: Sequence[Tuple[float, float]]):
    """Revolve an (r, z) polygon about the part Z axis (``xz`` origin plane)."""
    s = Sketch(part.xz())
    p = [Point(s, float(u), float(v)) for u, v in pts]
    shape = Polygon([Line(p[i], p[(i + 1) % len(p)]) for i in range(len(p))])
    part.add_operation(
        Lathe(shape, Axis(Line(Point(s, 0.0, -1.0), Point(s, 0.0, 1.0))))
    )


def face(part: Part, name: str, pos, z_axis=(0.0, 0.0, 1.0), x_axis=(1.0, 0.0, 0.0)):
    a = part.add_anchor(
        make_anchor(
            name, [float(v) for v in pos], z_axis=list(z_axis), x_axis=list(x_axis)
        )
    )
    return part.add_interface(PlaneFace(name=name), a)


__all__ = ["disc", "face", "ring_xz", "sketch_at", "tube"]
