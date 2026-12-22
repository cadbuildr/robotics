"""Geometry helpers shared by every hydraulics part.

:class:`HydraulicPart` adds operations at arbitrary frames (a revolve about
any axis, a prism along any axis) *and* keeps an analytic account of the
material they add or remove (``volume_mm3``: Pappus for revolves, area x
length for prisms, Steinmetz corrections where two equal bores cross), so
mass, ``__bom__()`` and the tests need no kernel. The account is exact as
long as added solids do not overlap and cuts lie inside material, which
every part guarantees by construction (or says where it does not).
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, Optional, Sequence, Tuple

from cadbuildr.foundation import (
    Axis,
    Circle,
    CompactPolygon,
    Extrusion,
    Lathe,
    Line,
    Part,
    Point,
    Sketch,
    anchor_plane,
    make_anchor,
)

from .threads import CosmeticThread, ThreadSpec

Pt = Tuple[float, float]
Vec = Tuple[float, float, float]

# Densities, g/cm3.
DENSITY: Dict[str, float] = {
    "steel": 7.85,
    "zinc-plated steel": 7.85,
    "stainless steel": 7.90,
    "cast iron": 7.20,
    "aluminium": 2.70,
    "brass": 8.50,
    "NBR": 1.30,
    "FKM": 1.85,
    "hose": 1.60,
    "chrome steel": 7.85,
}

COLOURS = {
    "steel": "#8d939a",
    "zinc": "#c4c8b8",
    "chrome": "#d9dde1",
    "aluminium": "#c8cdd2",
    "black": "#2b2d30",
    "NBR": "#1f2124",
    "hose": "#26282b",
    "paint_blue": "#2f5d9a",
    "paint_green": "#3e7d4a",
    "brass": "#c9b26b",
    "envelope": "#7fa7d9",
    "ferrule": "#b8bcc0",
}


# --------------------------------------------------------------------------- #
# Vector helpers
# --------------------------------------------------------------------------- #


def v_add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def v_sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def v_mul(a, s):
    return tuple(x * s for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(a) -> float:
    return math.sqrt(dot(a, a))


def unit(a) -> Vec:
    n = norm(a)
    if n < 1e-12:
        raise ValueError("zero-length direction")
    return tuple(x / n for x in a)


def perpendicular(a) -> Vec:
    """A unit vector perpendicular to ``a``."""
    a = unit(a)
    ref = (0.0, 0.0, 1.0) if abs(a[2]) < 0.9 else (1.0, 0.0, 0.0)
    return unit(cross(a, ref))


# --------------------------------------------------------------------------- #
# 2D helpers
# --------------------------------------------------------------------------- #


def polygon_area_centroid(pts: Sequence[Pt]) -> Tuple[float, float, float]:
    """Signed shoelace area and centroid (cx, cy) of a closed polygon."""
    a = cx = cy = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        c = x0 * y1 - x1 * y0
        a += c
        cx += (x0 + x1) * c
        cy += (y0 + y1) * c
    a *= 0.5
    if abs(a) < 1e-12:
        return 0.0, 0.0, 0.0
    return a, cx / (6 * a), cy / (6 * a)


def revolve_volume(pts: Sequence[Pt], angle_deg: float = 360.0) -> float:
    """Volume of a profile (r, t) revolved about the t axis (Pappus)."""
    a, cr, _ = polygon_area_centroid(pts)
    return abs(a) * abs(cr) * math.radians(angle_deg)


def hex_coords(af: float, cx: float = 0.0, cy: float = 0.0, rot_deg: float = 0.0):
    """Regular hexagon of width across flats ``af``: flat coords, area."""
    R = af / math.sqrt(3)
    c = []
    for i in range(6):
        a = math.radians(60 * i + rot_deg)
        c += [cx + R * math.cos(a), cy + R * math.sin(a)]
    return c, (math.sqrt(3) / 2) * af * af


def rect_coords(w: float, h: float, cx: float = 0.0, cy: float = 0.0):
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    return [x0, y0, x1, y0, x1, y1, x0, y1], w * h


def rounded_rect(w: float, h: float, r: float, cx: float = 0.0, cy: float = 0.0):
    """CompactPolygon coords/bulges of a w x h rectangle with corner radius
    r, and its exact area."""
    r = max(0.0, min(r, w / 2 - 1e-6, h / 2 - 1e-6))
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    if r <= 1e-9:
        coords, area = rect_coords(w, h, cx, cy)
        return coords, [0.0] * 4, area
    b = math.tan(math.radians(90) / 4)
    coords = [
        x0 + r, y0, x1 - r, y0, x1, y0 + r, x1, y1 - r,
        x1 - r, y1, x0 + r, y1, x0, y1 - r, x0, y0 + r,
    ]  # fmt: skip
    bulges = [0.0, b, 0.0, b, 0.0, b, 0.0, b]
    area = w * h - (4 - math.pi) * r * r
    return coords, bulges, area


def chamfered_square(e: float, c: float, cx: float = 0.0, cy: float = 0.0):
    """Square of side ``e`` with 45-degree corner chamfers of leg ``c``."""
    h = e / 2
    pts = [
        (h - c, -h), (h, -h + c), (h, h - c), (h - c, h),
        (-h + c, h), (-h, h - c), (-h, -h + c), (-h + c, -h),
    ]  # fmt: skip
    coords = []
    for x, y in pts:
        coords += [cx + x, cy + y]
    return coords, e * e - 2 * c * c


def dedupe(pts: Sequence[Pt], tol: float = 1e-9) -> list:
    """Drop consecutive duplicate profile points (zero-length edges)."""
    out: list = []
    for p in pts:
        if not out or abs(p[0] - out[-1][0]) > tol or abs(p[1] - out[-1][1]) > tol:
            out.append(p)
    if (
        len(out) > 1
        and abs(out[0][0] - out[-1][0]) <= tol
        and abs(out[0][1] - out[-1][1]) <= tol
    ):
        out.pop()
    return out


def steinmetz_quarter(r: float) -> float:
    """Volume where two perpendicular radius-``r`` bores meet at an elbow
    (one quarter of the Steinmetz bicylinder 16 r^3 / 3)."""
    return 4.0 * r**3 / 3.0


# --------------------------------------------------------------------------- #
# Part base
# --------------------------------------------------------------------------- #


class HydraulicPart(Part):
    """A Part that tracks its own volume and threads (see module doc)."""

    MATERIAL: ClassVar[str] = "steel"

    def _init_tracking(self, material: Optional[str] = None) -> None:
        if "volume_mm3" not in self.__dict__:
            object.__setattr__(self, "volume_mm3", 0.0)
            object.__setattr__(self, "threads", [])
            object.__setattr__(self, "material", material or self.MATERIAL)
            object.__setattr__(self, "_n_frames", 0)
            object.__setattr__(self, "estimated", [])

    def _track(self, v: float) -> None:
        self._init_tracking()
        object.__setattr__(self, "volume_mm3", self.volume_mm3 + v)

    @property
    def mass_kg(self) -> float:
        self._init_tracking()
        return self.volume_mm3 * DENSITY.get(self.material, 7.85) * 1e-6

    # -- frames ---------------------------------------------------------- #
    def anchor_at(self, name: str, pos: Sequence[float], z: Sequence[float], x=None):
        """Add (and return) an anchor ``name`` at ``pos`` with +Z = ``z``."""
        z = unit(z)
        x = unit(x) if x is not None else perpendicular(z)
        return self.add_anchor(
            make_anchor(
                name,
                tuple(float(v) for v in pos),
                z_axis=tuple(float(v) for v in z),
                x_axis=tuple(float(v) for v in x),
            )
        )

    def _hidden(self, pos, z, x=None):
        self._init_tracking()
        n = self._n_frames
        object.__setattr__(self, "_n_frames", n + 1)
        return self.anchor_at(f"_op{n}", pos, z, x)

    # -- operations ------------------------------------------------------ #
    def revolve(
        self,
        pts: Sequence[Pt],
        pos: Sequence[float] = (0.0, 0.0, 0.0),
        axis: Sequence[float] = (0.0, 0.0, 1.0),
        *,
        cut: bool = False,
        angle_deg: float = 360.0,
        track: bool = True,
    ):
        """Revolve the closed (r, t) profile ``pts`` about the line through
        ``pos`` along ``axis`` (t measured along ``axis``)."""
        ax = unit(axis)
        pts = dedupe(pts)
        anc = self._hidden(pos, perpendicular(ax), ax)
        s = Sketch(anchor_plane(anc))
        s.pencil.move_to(float(pts[0][1]), float(pts[0][0]))
        for r, t in pts[1:]:
            s.pencil.line_to(float(t), float(r))
        shape = s.pencil.close()
        line = Axis(Line(s.origin, Point(s, 1.0, 0.0)))
        if angle_deg >= 360.0:
            op = Lathe(shape, line, cut=cut)
        else:
            op = Lathe(shape, line, cut=cut, angle=float(angle_deg))
        self.add_operation(op)
        if track:
            v = revolve_volume(pts, angle_deg)
            self._track(-v if cut else v)
        return op

    def tube(self, r_out, r_in, t0, t1, pos=(0, 0, 0), axis=(0, 0, 1), **kw):
        """A hollow cylinder (r_in may be 0) from t0 to t1 along ``axis``."""
        return self.revolve(
            [(r_in, t0), (r_out, t0), (r_out, t1), (r_in, t1)], pos, axis, **kw
        )

    def prism(
        self,
        coords: Sequence[float],
        z0: float,
        z1: float,
        *,
        pos: Sequence[float] = (0.0, 0.0, 0.0),
        axis: Sequence[float] = (0.0, 0.0, 1.0),
        x_axis: Optional[Sequence[float]] = None,
        bulges: Optional[Sequence[float]] = None,
        area: Optional[float] = None,
        cut: bool = False,
        track: bool = True,
    ):
        """Extrude a CompactPolygon (flat coords in the frame at ``pos`` with
        +Z = ``axis``) from ``z0`` to ``z1``."""
        if (
            tuple(pos) == (0.0, 0.0, 0.0)
            and tuple(axis) == (0.0, 0.0, 1.0)
            and x_axis is None
        ):
            plane = self.xy()
        else:
            plane = anchor_plane(self._hidden(pos, axis, x_axis))
        s = Sketch(plane)
        n = len(coords) // 2
        shape = CompactPolygon(s, list(coords), list(bulges or [0.0] * n))
        op = Extrusion(shape, float(z1), float(z0), cut=cut)
        self.add_operation(op)
        if track:
            if area is None:
                pts = [(coords[2 * i], coords[2 * i + 1]) for i in range(n)]
                area = abs(polygon_area_centroid(pts)[0])
            v = area * abs(z1 - z0)
            self._track(-v if cut else v)
        return op

    def box(self, x0, x1, y0, y1, z0, z1, *, cut=False, track=True):
        return self.prism(
            [x0, y0, x1, y0, x1, y1, x0, y1], z0, z1, cut=cut, track=track
        )

    def disc(
        self,
        r,
        z0,
        z1,
        *,
        cx=0.0,
        cy=0.0,
        pos=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        x_axis=None,
        cut=False,
        track=True,
    ):
        """A cylinder (or cut) of radius ``r`` at (cx, cy) in the frame at
        ``pos`` (+Z = ``axis``) from z0 to z1."""
        if (
            tuple(pos) == (0.0, 0.0, 0.0)
            and tuple(axis) == (0.0, 0.0, 1.0)
            and x_axis is None
        ):
            plane = self.xy()
        else:
            plane = anchor_plane(self._hidden(pos, axis, x_axis))
        s = Sketch(plane)
        center = s.origin if (cx, cy) == (0.0, 0.0) else Point(s, float(cx), float(cy))
        op = Extrusion(Circle(center, float(r)), float(z1), float(z0), cut=cut)
        self.add_operation(op)
        if track:
            v = math.pi * r * r * abs(z1 - z0)
            self._track(-v if cut else v)
        return op

    def drill(self, pos, axis, r, depth, *, track=True):
        """Cut a hole of radius ``r`` from ``pos`` ``depth`` against ``axis``
        (``axis`` points out of the face)."""
        return self.disc(
            r, -float(depth), 0.0, pos=pos, axis=axis, cut=True, track=track
        )

    # -- threads --------------------------------------------------------- #
    def record_thread(self, anchor: str, spec: ThreadSpec, kind: str, length: float):
        self._init_tracking()
        t = CosmeticThread(
            anchor=anchor,
            designation=spec.designation,
            kind=kind,
            major=spec.major,
            minor=spec.minor_external if kind == "external" else spec.minor_internal,
            pitch=spec.pitch,
            length=round(float(length), 3),
            standard=spec.standard,
        )
        self.threads.append(t)
        return t

    def external_thread(
        self,
        spec: ThreadSpec,
        t0: float,
        length: float,
        *,
        anchor: str,
        pos=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        r_inner: float = 0.0,
        direction: int = 1,
        relief: bool = True,
    ):
        """A cosmetic external thread: a major-diameter cylinder from ``t0``
        over ``length`` (toward ``direction``), with a 30-degree lead chamfer
        to the minor diameter at the free end and (``relief``) a thread
        runout groove at the minor diameter next to ``t0``."""
        R, r = spec.major / 2, spec.minor_external / 2
        ch = min((R - r) / math.tan(math.radians(30)), 0.3 * length)
        g = min(1.5 * spec.pitch, 0.2 * length) if relief else 0.0
        d = 1 if direction >= 0 else -1
        t_end = t0 + d * length
        pts = [
            (r_inner, t0),
            (r, t0),
            (r, t0 + d * g),
            (R, t0 + d * g),
            (R, t_end - d * ch),
            (r, t_end),
            (r_inner, t_end),
        ]
        if d < 0:
            pts = list(reversed(pts))
        self.revolve(dedupe(pts), pos, axis)
        self.record_thread(anchor, spec, "external", length)
        return spec


def bbox_of(part: Any) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Axis-aligned bounding box (min, max) of a part from foundation's
    kernel-free extents estimate (its own frame)."""
    import numpy as np

    from cadbuildr.foundation.interference import estimate_part_extents

    ext = estimate_part_extents(part)
    lo = np.array([math.inf] * 3)
    hi = -lo
    for box in ext.boxes:
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    p = box.center + box.axes @ (box.half * np.array([sx, sy, sz]))
                    lo = np.minimum(lo, p)
                    hi = np.maximum(hi, p)
    return tuple(float(v) for v in lo), tuple(float(v) for v in hi)


def named(component: Any, name: str) -> Any:
    """Give a component its tree name (instead of ``part0`` / a class slug)."""
    component.name.value = name
    return component


def bom(part: Any, **fields: Any) -> dict:
    """Common BOM-contract dict (``cadbuildr-bom`` ``BomInfo`` keys)."""
    out = {k: v for k, v in fields.items() if v is not None}
    out.setdefault("procurement", "buy")
    vol = getattr(part, "volume_mm3", None)
    if vol and "mass_kg" not in out:
        out["mass_kg"] = round(part.mass_kg, 4)
        out["mass_source"] = "computed"
        out["volume_mm3"] = round(vol, 1)
    if getattr(part, "material", None):
        out.setdefault("material", part.material)
    if getattr(part, "estimated", None):
        out.setdefault("estimated", list(part.estimated))
    return out
