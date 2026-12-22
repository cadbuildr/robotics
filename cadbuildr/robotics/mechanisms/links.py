"""Links, sliders and guides: the parts planar linkages are built from.

Frames (mm, Z up, links lie in XY):

* ``Link`` — a flat bar from pivot ``a`` at the origin to pivot ``b`` at
  ``(length, 0)``, ``z = 0 .. thickness``. Anchors ``a_bottom`` / ``b_bottom``
  (outward -Z) and ``a_top`` / ``b_top`` (+Z), each carrying a ``PivotBottom``
  / ``PivotTop`` interface: a link's bottom pivot pins onto the top pivot of
  the link below it with a revolute joint whose angle is measured from the
  lower link's +X. ``mid_top`` / ``mid_bottom`` (and the interfaces) sit at
  ``coupler_point`` when one is given (a ternary link for coupler curves).
* ``SlideGuide`` — a straight rail along +X (``z = 0 .. height``) with a pin
  pivot ``pivot_top`` at the origin (a crank sits on it) and a ``SlideWay``
  ``way`` on its top face whose +Z runs along +X.
* ``SliderBlock`` — a block riding a guide (``SlideShoe`` ``shoe``) with a
  pivot on top (``pivot_top``) for a connecting rod.
"""

from __future__ import annotations

import math
from typing import List, Literal, Optional, Tuple

from cadbuildr.foundation import (
    Circle,
    Extrusion,
    Part,
    Point,
    Polygon,
    Sketch,
    make_anchor,
)
from cadbuildr.foundation.library import Num
from cadbuildr.robotics._library import part

from .interfaces import PivotBottom, PivotTop, SlideShoe, SlideWay
from .kinematics import MechanismError

__all__ = ["Link", "SlideGuide", "SliderBlock", "Yoke", "stadium_points", "LINK_COLORS"]

#: Paint per role so a linkage reads at a glance.
LINK_COLORS = {
    "ground": "#5b6470",
    "crank": "#d9822b",
    "coupler": "#3d8bd9",
    "rocker": "#4caf50",
    "slider": "#c2453d",
}


def stadium_points(
    length: float, width: float, segments: int = 12
) -> List[Tuple[float, float]]:
    """Closed stadium (counter-clockwise) around the segment (0,0)-(length,0)."""
    r = width / 2.0
    pts: List[Tuple[float, float]] = []
    for i in range(segments + 1):  # right cap, -90 -> +90 deg
        a = -math.pi / 2 + math.pi * i / segments
        pts.append((length + r * math.cos(a), r * math.sin(a)))
    for i in range(segments + 1):  # left cap, +90 -> 270 deg
        a = math.pi / 2 + math.pi * i / segments
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def _pivot_pair(
    part_: Part, name: str, xy: Tuple[float, float], top_z: float, d: float
) -> None:
    x, y = xy
    bottom = part_.add_anchor(make_anchor(f"{name}_bottom", (x, y, 0.0), z_down=True))
    top = part_.add_anchor(make_anchor(f"{name}_top", (x, y, float(top_z))))
    part_.add_interface(PivotBottom(d=float(d)), bottom)
    part_.add_interface(PivotTop(d=float(d)), top)


@part(
    category="Linkages/Links",
    name="Link",
    description="Flat link bar with a pin hole at each end (pivots a and b, length = centre distance); pins onto other links by PivotTop / PivotBottom.",
    configurations={
        "Crank 30": dict(length=30, width=12, thickness=4, pin=4),
        "Bar 100": dict(length=100, width=14, thickness=4, pin=4),
        "Heavy 150": dict(length=150, width=20, thickness=6, pin=6),
    },
)
class Link(Part):
    """Flat link bar between two pin holes.

    Args:
        length: pivot centre distance (a at the origin, b on +X).
        width: bar width.
        thickness: bar thickness (one stacking layer).
        pin: pin hole diameter.
        coupler_point_x: x of an optional third pivot (coupler point), 0 = none.
        coupler_point_y: y of that third pivot.
        role: colour role (ground, crank, coupler, rocker).
    """

    def __init__(
        self,
        length: Num(min=5, max=600, step=1) = 80,
        width: Num(min=4, max=60, step=1) = 12,
        thickness: Num(min=1, max=20, step=0.5) = 4,
        pin: Num(min=1, max=20, step=0.5) = 4,
        coupler_point_x: Num(min=-300, max=600, step=1) = 0,
        coupler_point_y: Num(min=-300, max=300, step=1) = 0,
        role: Literal["ground", "crank", "coupler", "rocker"] = "coupler",
    ):
        length, width, thickness, pin = (
            float(length),
            float(width),
            float(thickness),
            float(pin),
        )
        if not length > 0:
            raise MechanismError(f"Link length must be > 0 (got {length})")
        if pin >= width - 1.0:
            raise MechanismError(
                f"Link pin hole ({pin:g}) must be at least 1 mm narrower than "
                f"the bar ({width:g})"
            )
        sk = Sketch(self.xy())
        self.add_operation(
            Extrusion(Polygon.from_points(sk, stadium_points(length, width)), thickness)
        )
        cp = (float(coupler_point_x), float(coupler_point_y))
        has_cp = abs(cp[0]) > 1e-9 or abs(cp[1]) > 1e-9
        on_bar = abs(cp[1]) < 1e-9 and 0.0 <= cp[0] <= length
        if has_cp and not on_bar:
            # Web from the bar to the coupler point (a ternary plate).
            web = Sketch(self.xy())
            tri = _web_points(length, width, cp)
            self.add_operation(Extrusion(Polygon.from_points(web, tri), thickness))
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), cp[0], cp[1]), width / 2.0),
                    thickness,
                )
            )
        holes = [(0.0, 0.0), (length, 0.0)] + ([cp] if has_cp else [])
        for x, y in holes:
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), x, y), pin / 2.0),
                    thickness,
                    cut=True,
                )
            )
        self.length, self.width, self.thickness, self.pin = (
            length,
            width,
            thickness,
            pin,
        )
        self.coupler_point = cp if has_cp else None
        _pivot_pair(self, "a", (0.0, 0.0), thickness, pin)
        _pivot_pair(self, "b", (length, 0.0), thickness, pin)
        if has_cp:
            _pivot_pair(self, "p", cp, thickness, pin)
        self.add_anchor(make_anchor("center", (length / 2.0, 0.0, thickness / 2.0)))
        self.role = role
        self.paint(LINK_COLORS.get(role, LINK_COLORS["coupler"]))


def _web_points(
    length: float, width: float, cp: Tuple[float, float]
) -> List[Tuple[float, float]]:
    """Triangle joining the bar to the coupler point (convex hull of three
    discs approximated by its centre triangle widened by the bar half-width)."""
    pts = [(0.0, 0.0), (length, 0.0), cp]
    cx = sum(p[0] for p in pts) / 3.0
    cy = sum(p[1] for p in pts) / 3.0
    grown = []
    for x, y in pts:
        dx, dy = x - cx, y - cy
        n = math.hypot(dx, dy) or 1.0
        grown.append((x + dx / n * width * 0.3, y + dy / n * width * 0.3))
    # counter-clockwise
    area = sum(
        grown[i][0] * grown[(i + 1) % 3][1] - grown[(i + 1) % 3][0] * grown[i][1]
        for i in range(3)
    )
    return grown if area > 0 else list(reversed(grown))


@part(
    category="Linkages/Sliders",
    name="Slide guide",
    description="Straight rail along +X with a crank pivot at its origin and a SlideWay on top; the ground of a slider-crank or scotch yoke.",
)
class SlideGuide(Part):
    """Straight rail with a crank pivot at the origin.

    Args:
        length: rail length along +X (from -crank clearance to the far end).
        width: rail width (along Y).
        height: rail height (z = 0 .. height).
        back: how far the rail extends behind the crank pivot (-X).
        pin: crank pivot pin diameter.
        way_width: slot / way width the slider shoe must match.
    """

    def __init__(
        self,
        length: Num(min=40, max=1000, step=5) = 220,
        width: Num(min=10, max=100, step=1) = 30,
        height: Num(min=2, max=40, step=1) = 6,
        back: Num(min=10, max=300, step=1) = 40,
        pin: Num(min=1, max=20, step=0.5) = 4,
        way_width: Num(min=4, max=100, step=1) = 16,
    ):
        length, width, height, back = (
            float(length),
            float(width),
            float(height),
            float(back),
        )
        sk = Sketch(self.xy())
        pts = [(-back, -width / 2), (length - back, -width / 2)]
        pts += [(length - back, width / 2), (-back, width / 2)]
        self.add_operation(Extrusion(Polygon.from_points(sk, pts), height))
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(pin) / 2.0),
                height,
                cut=True,
            )
        )
        self.length, self.width, self.height, self.back = length, width, height, back
        top = self.add_anchor(make_anchor("pivot_top", (0.0, 0.0, height)))
        self.add_interface(PivotTop(d=float(pin)), top)
        way = self.add_anchor(
            make_anchor(
                "way", (0.0, 0.0, height), z_axis=(1.0, 0.0, 0.0), x_axis=(0, 0, 1)
            )
        )
        self.add_interface(SlideWay(width=float(way_width)), way)
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.paint(LINK_COLORS["ground"])


@part(
    category="Linkages/Sliders",
    name="Slider block",
    description="Block that rides a SlideGuide (SlideShoe) with a pin pivot on top for a connecting rod.",
)
class SliderBlock(Part):
    """Slider block with a top pivot.

    Args:
        length: block length along the stroke.
        width: block width.
        height: block height (its top pivot is one link layer up when equal to the link thickness).
        pin: top pivot pin diameter.
        way_width: way width (must match the guide's).
    """

    def __init__(
        self,
        length: Num(min=6, max=200, step=1) = 24,
        width: Num(min=6, max=100, step=1) = 20,
        height: Num(min=2, max=60, step=0.5) = 4,
        pin: Num(min=1, max=20, step=0.5) = 4,
        way_width: Num(min=4, max=100, step=1) = 16,
    ):
        length, width, height = float(length), float(width), float(height)
        sk = Sketch(self.xy())
        pts = [(-length / 2, -width / 2), (length / 2, -width / 2)]
        pts += [(length / 2, width / 2), (-length / 2, width / 2)]
        self.add_operation(Extrusion(Polygon.from_points(sk, pts), height))
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(pin) / 2.0),
                height,
                cut=True,
            )
        )
        self.length, self.width, self.height = length, width, height
        shoe = self.add_anchor(
            make_anchor(
                "shoe", (0.0, 0.0, 0.0), z_axis=(1.0, 0.0, 0.0), x_axis=(0, 0, 1)
            )
        )
        self.add_interface(SlideShoe(width=float(way_width)), shoe)
        top = self.add_anchor(make_anchor("pivot_top", (0.0, 0.0, height)))
        self.add_interface(PivotTop(d=float(pin)), top)
        self.paint(LINK_COLORS["slider"])


@part(
    category="Linkages/Sliders",
    name="Scotch yoke",
    description="Slotted yoke with an output rod: a crank pin in its slot turns rotation into pure harmonic sliding; rides a SlideGuide on a foot (SlideShoe).",
)
class Yoke(Part):
    """Scotch yoke. Origin on the slot centre at the guide face (z = 0); the
    slotted plate is one layer up (``z = layer .. 2 layer``), the slot along
    Y; the output rod runs along +X with a foot down to the guide.

    Args:
        crank: crank radius (slot length = 2 crank + pin + clearance).
        pin: crank pin diameter (slot width = pin + clearance).
        layer: link layer thickness.
        rod_length: output rod length past the yoke plate.
        way_width: guide way width.
    """

    def __init__(
        self,
        crank: Num(min=5, max=200, step=1) = 30,
        pin: Num(min=1, max=20, step=0.5) = 4,
        layer: Num(min=1, max=20, step=0.5) = 4,
        rod_length: Num(min=10, max=600, step=1) = 80,
        way_width: Num(min=4, max=100, step=1) = 16,
    ):
        r, d, t, L = float(crank), float(pin), float(layer), float(rod_length)
        clr = 0.3
        half_slot = r + d / 2 + clr
        w = d + clr
        plate_w = w + 12.0
        plate_h = 2 * half_slot + 12.0
        sk = Sketch(self.xy())
        plate = [(-plate_w / 2, -plate_h / 2), (plate_w / 2, -plate_h / 2)]
        plate += [(plate_w / 2, plate_h / 2), (-plate_w / 2, plate_h / 2)]
        self.add_operation(Extrusion(Polygon.from_points(sk, plate), t, 2 * t))
        slot = stadium_points(2 * (half_slot - w / 2), w, 8)
        slot = [(y, x - (half_slot - w / 2)) for x, y in slot]  # along Y
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), slot), t, 2 * t, cut=True)
        )
        rod_w = 10.0
        x0 = plate_w / 2
        rod = [(x0, -rod_w / 2), (x0 + L, -rod_w / 2), (x0 + L, rod_w / 2)]
        rod += [(x0, rod_w / 2)]
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), rod), t, 2 * t)
        )
        foot_x = r + d + 8.0  # clear of the crank sweep
        if foot_x + 10 > x0 + L:
            raise MechanismError(f"Yoke rod_length must exceed {foot_x + 10 - x0:g} mm")
        foot = [(foot_x, -rod_w / 2), (x0 + L, -rod_w / 2), (x0 + L, rod_w / 2)]
        foot += [(foot_x, rod_w / 2)]
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), foot), 0.0, t)
        )
        shoe = self.add_anchor(
            make_anchor(
                "shoe", (0.0, 0.0, 0.0), z_axis=(1.0, 0.0, 0.0), x_axis=(0, 0, 1)
            )
        )
        self.add_interface(SlideShoe(width=float(way_width)), shoe)
        # Pin-in-slot frame: +X along the slot (Y), +Z up, on the slot plane.
        self.add_anchor(
            make_anchor("slot", (0.0, 0.0, t), z_axis=(0, 0, 1), x_axis=(0, 1, 0))
        )
        self.add_anchor(
            make_anchor("rod_end", (x0 + L, 0.0, 1.5 * t), z_axis=(1, 0, 0))
        )
        self.crank, self.layer = r, t
        self.paint(LINK_COLORS["slider"])


def link_for(
    role: str,
    length: float,
    width: float,
    thickness: float,
    pin: float,
    coupler_point: Optional[Tuple[float, float]] = None,
) -> Link:
    """A :class:`Link` painted for its role."""
    cx, cy = coupler_point or (0.0, 0.0)
    return Link(
        length=length,
        width=width,
        thickness=thickness,
        pin=pin,
        coupler_point_x=cx,
        coupler_point_y=cy,
        role=role,
    )
