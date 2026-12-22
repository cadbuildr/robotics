"""Geometry helpers shared by every pneumatics part.

:class:`PneumaticPart` adds operations *and* keeps an analytic account of
the material they add or remove (``volume_mm3``: Pappus for lathes,
area x length for prisms, the exact cone frustum for countersinks), so a
part's mass, its ``__bom__()`` and the tests do not need a kernel. The
account is exact as long as cuts lie inside the material they cut, which
every part here guarantees by construction (and says where it does not).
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
    Point3D,
    Sketch,
    Thread,
    anchor_plane,
    make_anchor,
)

from .threads import CosmeticThread, ThreadSpec, thread_spec

Pt = Tuple[float, float]

# Densities, g/cm3.
DENSITY: Dict[str, float] = {
    "aluminium": 2.70,
    "die-cast aluminium": 2.70,
    "steel": 7.85,
    "galvanised steel": 7.85,
    "stainless steel": 7.90,
    "brass": 8.50,
    "nickel-plated brass": 8.50,
    "zinc die-cast": 6.60,
    "POM": 1.41,
    "PBT": 1.31,
    "PU": 1.20,
    "PA12": 1.02,
    "sintered bronze": 6.20,
    "cast iron": 7.20,
}

# Render colours.
COLOURS = {
    "aluminium": "#c8cdd2",
    "anodised": "#b9c0c8",
    "steel": "#9ea4ab",
    "chrome": "#d9dde1",
    "brass": "#c9b26b",
    "black": "#2b2d30",
    "blue": "#2f6db5",
    "PU": "#3d7bd9",
    "PA12": "#e8e4d8",
    "POM": "#f2f2f0",
    "bronze": "#a97142",
    "envelope": "#7fa7d9",
}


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


def lathe_volume(pts: Sequence[Pt], angle_deg: float = 360.0) -> float:
    """Volume of a profile (r, z) revolved about z (Pappus)."""
    a, cx, _ = polygon_area_centroid(pts)
    return abs(a) * abs(cx) * math.radians(angle_deg)


def rounded_rect(w: float, h: float, r: float, cx: float = 0.0, cy: float = 0.0):
    """CompactPolygon coords/bulges of a w x h rectangle with corner radius
    r, and its exact area."""
    r = max(0.0, min(r, w / 2 - 1e-6, h / 2 - 1e-6))
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    if r <= 1e-9:
        coords = [x0, y0, x1, y0, x1, y1, x0, y1]
        return coords, [0.0] * 4, w * h
    b = math.tan(math.radians(90) / 4)
    coords = [
        x0 + r, y0, x1 - r, y0, x1, y0 + r, x1, y1 - r,
        x1 - r, y1, x0 + r, y1, x0, y1 - r, x0, y0 + r,
    ]  # fmt: skip
    bulges = [0.0, b, 0.0, b, 0.0, b, 0.0, b]
    area = w * h - (4 - math.pi) * r * r
    return coords, bulges, area


def slot_outline(length: float, width: float, cx: float = 0.0, cy: float = 0.0):
    """Stadium (obround) along x: coords, bulges, area."""
    r = width / 2
    s = max(0.0, length - width) / 2
    b = math.tan(math.radians(180) / 4)
    coords = [cx - s, cy - r, cx + s, cy - r, cx + s, cy + r, cx - s, cy + r]
    return coords, [0.0, b, 0.0, b], 2 * s * width + math.pi * r * r


class PneumaticPart(Part):
    """A Part that tracks its own volume and threads (see module doc)."""

    MATERIAL: ClassVar[str] = "aluminium"

    def _init_tracking(self, material: Optional[str] = None) -> None:
        if "volume_mm3" not in self.__dict__:
            object.__setattr__(self, "volume_mm3", 0.0)
            object.__setattr__(self, "threads", [])
            object.__setattr__(self, "material", material or self.MATERIAL)

    # -- accounting ------------------------------------------------------ #
    def _track(self, v: float) -> None:
        self._init_tracking()
        object.__setattr__(self, "volume_mm3", self.volume_mm3 + v)

    @property
    def mass_kg(self) -> float:
        self._init_tracking()
        return self.volume_mm3 * DENSITY.get(self.material, 2.7) * 1e-6

    # -- operations ------------------------------------------------------ #
    def lathe(
        self,
        pts: Sequence[Pt],
        cut: bool = False,
        angle_deg: float = 360.0,
        track: bool = True,
    ):
        """Revolve the (r, z) profile ``pts`` about the part Z axis."""
        s = Sketch(self.xz())
        s.pencil.move_to(*pts[0])
        for p in pts[1:]:
            s.pencil.line_to(*p)
        shape = s.pencil.close()
        top = max(z for _, z in pts) + 1.0
        axis = Axis(Line(s.origin, Point(s, 0, top)))
        if angle_deg >= 360.0:
            op = Lathe(shape, axis, cut=cut)
        else:
            op = Lathe(shape, axis, cut=cut, angle=float(angle_deg))
        self.add_operation(op)
        if track:
            v = lathe_volume(pts, angle_deg)
            self._track(-v if cut else v)
        return op

    def prism(
        self,
        coords: Sequence[float],
        z0: float,
        z1: float,
        *,
        bulges: Optional[Sequence[float]] = None,
        area: Optional[float] = None,
        plane: Any = None,
        cut: bool = False,
        track: bool = True,
    ):
        """Extrude a CompactPolygon (flat coords) from ``z0`` to ``z1`` along
        the plane normal (default: the part XY plane)."""
        s = Sketch(plane if plane is not None else self.xy())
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

    def box(self, x0, x1, y0, y1, z0, z1, *, cut=False, plane=None, track=True):
        return self.prism(
            [x0, y0, x1, y0, x1, y1, x0, y1], z0, z1, cut=cut, plane=plane, track=track
        )

    def disc(self, r, z0, z1, *, cx=0.0, cy=0.0, cut=False, plane=None, track=True):
        """A cylinder (or cylindrical cut) of radius ``r`` on ``plane``."""
        s = Sketch(plane if plane is not None else self.xy())
        center = s.origin if (cx, cy) == (0.0, 0.0) else Point(s, cx, cy)
        op = Extrusion(Circle(center, float(r)), float(z1), float(z0), cut=cut)
        self.add_operation(op)
        if track:
            v = math.pi * r * r * abs(z1 - z0)
            self._track(-v if cut else v)
        return op

    def drill(self, anchor, r, depth, *, track=True):
        """Cut a hole of radius ``r`` from ``anchor`` ``depth`` against its +Z."""
        plane = anchor_plane(anchor)
        return self.disc(r, -float(depth), 0.0, cut=True, plane=plane, track=track)

    def countersink(self, anchor, r_top, r_bottom, *, track=True):
        """45-degree countersink (cone frustum) from ``anchor`` downward."""
        h = r_top - r_bottom
        if h <= 0:
            return None
        s = Sketch(anchor_plane(anchor))
        op = Extrusion(
            Circle(s.origin, float(r_top)),
            0.0,
            -h,
            cut=True,
            taper=1.0 - r_bottom / r_top,
        )
        self.add_operation(op)
        if track:
            v = math.pi * h / 3 * (r_top**2 + r_top * r_bottom + r_bottom**2)
            # The cone sits on top of the hole cut below it: remove only the
            # ring outside the hole radius r_bottom.
            self._track(-(v - math.pi * r_bottom**2 * h))
        return op

    # -- threads --------------------------------------------------------- #
    def record_thread(
        self,
        anchor: str,
        spec: ThreadSpec,
        kind: str,
        length: float,
        modeled: bool = False,
    ) -> CosmeticThread:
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
            modeled=modeled,
        )
        self.threads.append(t)
        return t

    def threaded_port(
        self, anchor, thread: str, depth: Optional[float] = None, *, track=True
    ):
        """An internal (female) thread at ``anchor`` (+Z out of the face):
        tap-drill bore ``depth`` deep with a 45-degree countersink to the
        major diameter. Returns the :class:`ThreadSpec`."""
        spec = thread_spec(thread)
        depth = spec.port_depth() if depth is None else float(depth)
        r_minor = spec.minor_internal / 2
        self.drill(anchor, r_minor, depth, track=track)
        self.countersink(anchor, spec.major / 2, r_minor, track=track)
        self.record_thread(anchor.name.value, spec, "internal", depth)
        return spec

    def external_thread_z(
        self,
        thread: str,
        z0: float,
        length: float,
        *,
        anchor: str,
        direction: int = 1,
        modeled: bool = False,
        r_inner: float = 0.0,
    ) -> ThreadSpec:
        """A cosmetic external thread along the part Z axis: a major-diameter
        cylinder from ``z0`` over ``length`` (``direction`` +1 / -1) with a
        30-degree lead chamfer down to the minor diameter at the free end
        and a runout groove at the minor diameter. ``r_inner`` > 0 keeps a
        through bore. ``modeled`` adds the ISO helical thread (metric only)."""
        spec = thread_spec(thread)
        R, r = spec.major / 2, spec.minor_external / 2
        ch = min((R - r) * math.tan(math.radians(60)), 0.4 * length)
        g = min(spec.pitch, 0.2 * length)
        d = direction
        z_end = z0 + d * length
        pts = [
            (r_inner, z0),
            (r, z0),
            (r, z0 + d * g),
            (R, z0 + d * g),
            (R, z_end - d * ch),
            (r, z_end),
            (r_inner, z_end),
        ]
        if d < 0:
            pts = list(reversed(pts))
        self.lathe(pts)
        if modeled and spec.family == "metric":
            from cadbuildr.stdlib.common import iso_thread_profile

            H = spec.pitch * math.sqrt(3) / 2
            profile = iso_thread_profile(Sketch(self.xz()), spec.pitch, external=True)
            lo = min(z0, z_end)
            self.add_operation(
                Thread(
                    profile=profile,
                    pitch=spec.pitch,
                    height=max(length - 2 * spec.pitch - g, spec.pitch),
                    radius=R - H / 4,
                    center=Point3D(0, 0, lo + (g if d > 0 else ch) + spec.pitch / 2),
                    dir=Point3D(0, 0, 1),
                )
            )
        self.record_thread(
            anchor,
            spec,
            "external",
            length,
            modeled=modeled and spec.family == "metric",
        )
        return spec


def hex_coords(af: float, cx: float = 0.0, cy: float = 0.0, rot_deg: float = 0.0):
    """Regular hexagon of width across flats ``af``: coords, area."""
    R = af / math.sqrt(3)
    c = []
    for i in range(6):
        a = math.radians(60 * i + rot_deg)
        c += [cx + R * math.cos(a), cy + R * math.sin(a)]
    return c, (math.sqrt(3) / 2) * af * af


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


def anchor_at(part, name, pos, z_axis=(0, 0, 1), x_axis=None):
    """Add (and return) an anchor; ``x_axis`` defaults to a perpendicular."""
    if x_axis is None:
        zx, zy, zz = z_axis
        x_axis = (1, 0, 0) if abs(zx) < 0.9 else (0, 0, 1)
    return part.add_anchor(
        make_anchor(name, tuple(float(v) for v in pos), z_axis=z_axis, x_axis=x_axis)
    )


def named(component: Any, name: str) -> Any:
    """Give a component its tree name (instead of ``part0`` / a class slug)."""
    component.name.value = name
    return component
