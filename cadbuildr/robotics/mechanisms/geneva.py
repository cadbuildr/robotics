"""External Geneva drive: slotted wheel, pin driver with locking disc, base.

Frames (mm, Z up):

* ``GenevaWheel`` — wheel on its axis (origin), ``z = 0 .. thickness``; slot
  0 points along **-X** (toward a driver on the wheel's -X side), slots every
  ``360 / n`` deg; the concave locking arcs sit between them.
* ``GenevaDriver`` — locking disc (``z = 0 .. thickness``) and crank arm with
  the drive pin on +X at the crank radius (one layer up: the pin reaches down
  into the wheel layer... both share the wheel layer, the arm rides above).
  At driver angle 0 the pin sits at the bottom of the wheel slot that faces it.
* ``GenevaBase`` — plate with the driver pivot at the origin and the wheel
  pivot at ``(center_distance, 0)``.

``GenevaDrive`` (assembly) sets the wheel from the driver angle with
:func:`~cadbuildr.robotics.mechanisms.kinematics.geneva_wheel_angle` (indexing +
dwell).
"""

from __future__ import annotations

import math
from typing import List, Tuple

from cadbuildr.foundation import (
    Assembly,
    Circle,
    Extrusion,
    Part,
    Point,
    Polygon,
    Sketch,
    StringParameter,
    make_anchor,
)
from cadbuildr.foundation.library import Num
from cadbuildr.robotics._library import assembly, part

from .interfaces import PivotBottom, PivotTop
from .kinematics import MechanismError, geneva_geometry, geneva_wheel_angle
from .links import LINK_COLORS

__all__ = ["GenevaBase", "GenevaDrive", "GenevaDriver", "GenevaWheel"]

WHEEL_COLOR = "#3d8bd9"
DRIVER_COLOR = "#d9822b"


def _arc(cx, cy, r, a0, a1, n) -> List[Tuple[float, float]]:
    return [
        (
            cx + r * math.cos(a0 + (a1 - a0) * i / n),
            cy + r * math.sin(a0 + (a1 - a0) * i / n),
        )
        for i in range(n + 1)
    ]


def _pivots(part_: Part, t: float, d: float, at=(0.0, 0.0), prefix: str = "") -> None:
    x, y = at
    bottom = part_.add_anchor(make_anchor(f"{prefix}bottom", (x, y, 0.0), z_down=True))
    top = part_.add_anchor(make_anchor(f"{prefix}top", (x, y, t)))
    part_.add_interface(PivotBottom(d=d), bottom)
    part_.add_interface(PivotTop(d=d), top)


def _wheel_layout(g, rp: float, clr: float) -> dict:
    """Shared wheel / driver sizes: slot half-width and bottom, outer radius,
    locking arc radius (the driver's locking disc is that minus ``clr``)."""
    n, c, a, rw = g.slots, g.center_distance, g.crank_radius, g.wheel_radius
    h = rp + clr
    r_out = math.sqrt(rw * rw + rp * rp)
    slot_bottom = c - a - h
    pitch = 2 * math.pi / n
    corner = math.asin(min(h / r_out, 1.0))  # slot mouth corner, from the slot axis
    room = pitch / 2 - corner - math.radians(2.0)  # rim left for the locking arc
    if room <= 0:
        raise MechanismError(
            f"Geneva pin ({2 * rp:g} mm) too wide for {n} slots at this centre "
            "distance: raise center_distance or use fewer slots"
        )
    lock = a - rp - 1.5

    # Largest locking radius whose arc stays inside the rim between two slots:
    # the arc meets the outer circle at +-delta around the mid line.
    def delta(L: float) -> float:
        cos_d = (r_out**2 + c * c - L * L) / (2 * r_out * c)
        return math.acos(max(-1.0, min(1.0, cos_d)))

    while lock > 2.0 and delta(lock) > room:
        lock -= 0.25
    if lock <= 2.0:
        raise MechanismError("Geneva pin too large for this crank radius")
    return {
        "half_width": h,
        "outer_radius": r_out,
        "slot_bottom": slot_bottom,
        "lock_radius": lock,
        "lock_delta": delta(lock),
        "corner": corner,
    }


def _wheel_outline(g, lay: dict) -> List[Tuple[float, float]]:
    """Counter-clockwise wheel outline: per slot (axis at pi + k * pitch) the
    slot walls and round bottom, then rim, locking arc, rim to the next slot."""
    n, c = g.slots, g.center_distance
    h, r_out, sb = lay["half_width"], lay["outer_radius"], lay["slot_bottom"]
    lock, dl, corner = lay["lock_radius"], lay["lock_delta"], lay["corner"]
    pitch = 2 * math.pi / n
    mouth = math.sqrt(r_out * r_out - h * h)
    pts: List[Tuple[float, float]] = []

    def local(axis: float, x: float, y: float) -> Tuple[float, float]:
        ca, sa = math.cos(axis), math.sin(axis)
        return (x * ca - y * sa, x * sa + y * ca)

    for k in range(n):
        axis = math.pi + k * pitch
        # slot: in along the -h wall, round bottom, out along the +h wall
        pts.append(local(axis, mouth, -h))
        pts.append(local(axis, sb + h, -h))
        for i in range(1, 12):
            a = -math.pi / 2 - math.pi * i / 12
            pts.append(local(axis, sb + h + h * math.cos(a), h * math.sin(a)))
        pts.append(local(axis, sb + h, h))
        pts.append(local(axis, mouth, h))
        # rim, locking arc, rim
        mid = axis + pitch / 2
        pts += _arc(0.0, 0.0, r_out, axis + corner, mid - dl, 6)[1:]
        cx, cy = c * math.cos(mid), c * math.sin(mid)
        ps = pts[-1]
        pe = (r_out * math.cos(mid + dl), r_out * math.sin(mid + dl))
        near = mid + math.pi

        def rel(p):
            ang = math.atan2(p[1] - cy, p[0] - cx) - near
            return math.atan2(math.sin(ang), math.cos(ang))

        gs, ge = rel(ps), rel(pe)
        for i in range(1, 24):
            ang = near + gs + (ge - gs) * i / 24
            pts.append((cx + lock * math.cos(ang), cy + lock * math.sin(ang)))
        pts += _arc(0.0, 0.0, r_out, mid + dl, axis + pitch - corner, 6)[:-1]
    return pts


@part(
    category="Intermittent/Geneva",
    name="Geneva wheel",
    description="Slotted Geneva wheel (n radial slots, concave locking arcs) sized from the centre distance and pin diameter.",
    configurations={
        "4 slots": dict(slots=4),
        "6 slots": dict(slots=6),
        "8 slots": dict(slots=8, center_distance=80),
    },
)
class GenevaWheel(Part):
    """Geneva wheel.

    Args:
        slots: number of slots (index = 360 / slots per driver turn).
        center_distance: wheel to driver axis distance.
        pin_diameter: drive pin diameter (slot width = pin + clearance).
        thickness: wheel thickness.
        bore: axle bore diameter.
        clearance: running clearance of slot and locking arcs.
    """

    def __init__(
        self,
        slots: Num(min=3, max=18, step=1, integer=True, unit=None) = 6,
        center_distance: Num(min=20, max=400, step=1) = 60,
        pin_diameter: Num(min=1, max=30, step=0.5) = 5,
        thickness: Num(min=1, max=30, step=0.5) = 5,
        bore: Num(min=1, max=30, step=0.5) = 6,
        clearance: Num(min=0, max=2, step=0.05) = 0.2,
    ):
        g = geneva_geometry(int(slots), float(center_distance), float(pin_diameter))
        rp = float(pin_diameter) / 2.0
        clr = float(clearance)
        lay = _wheel_layout(g, rp, clr)
        if lay["slot_bottom"] <= float(bore) / 2.0 + 1.0:
            raise MechanismError(
                f"Geneva wheel slots ({g.slots}) reach the bore: raise "
                "center_distance or lower the slot count / pin"
            )
        self.lock_radius = lay["lock_radius"]
        r_out = lay["outer_radius"]
        n = g.slots
        pts = _wheel_outline(g, lay)
        t = float(thickness)
        self.add_operation(Extrusion(Polygon.from_points(Sketch(self.xy()), pts), t))
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(bore) / 2.0),
                t,
                cut=True,
            )
        )
        self.geometry, self.thickness, self.slots = g, t, n
        self.outer_radius = r_out
        _pivots(self, t, float(bore))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.paint(WHEEL_COLOR)


@part(
    category="Intermittent/Geneva",
    name="Geneva driver",
    description="Geneva drive crank: locking disc with clearance cut, crank arm and drive pin on +X.",
)
class GenevaDriver(Part):
    """Geneva driver (pin on +X at the crank radius).

    Args:
        slots: slot count of the wheel it drives.
        center_distance: driver to wheel axis distance.
        pin_diameter: drive pin diameter.
        thickness: locking disc thickness (the wheel layer).
        bore: shaft bore diameter.
        clearance: running clearance.
    """

    def __init__(
        self,
        slots: Num(min=3, max=18, step=1, integer=True, unit=None) = 6,
        center_distance: Num(min=20, max=400, step=1) = 60,
        pin_diameter: Num(min=1, max=30, step=0.5) = 5,
        thickness: Num(min=1, max=30, step=0.5) = 5,
        bore: Num(min=1, max=30, step=0.5) = 6,
        clearance: Num(min=0, max=2, step=0.05) = 0.2,
    ):
        g = geneva_geometry(int(slots), float(center_distance), float(pin_diameter))
        c, a = g.center_distance, g.crank_radius
        rp = float(pin_diameter) / 2.0
        t = float(thickness)
        lay = _wheel_layout(g, rp, float(clearance))
        lock_r = lay["lock_radius"] - float(clearance)
        r_out = lay["outer_radius"] + float(clearance)
        # Locking disc minus the clearance cut that lets the wheel turn while
        # the pin is engaged (a circle of the wheel's outer radius at +X).
        # Cut half-angle where the two circles cross:
        cos_cross = (lock_r**2 + c * c - r_out**2) / (2 * lock_r * c)
        cross = math.acos(max(-1.0, min(1.0, cos_cross)))
        outline = _arc(0.0, 0.0, lock_r, cross, 2 * math.pi - cross, 96)
        # back along the wheel-clearance circle (centre (c, 0)), concave side
        p_end = outline[-1]
        a_end = math.atan2(p_end[1], p_end[0] - c)
        a_start = math.atan2(outline[0][1], outline[0][0] - c)
        if a_end < 0:
            a_end += 2 * math.pi
        if a_start < 0:
            a_start += 2 * math.pi
        outline += _arc(c, 0.0, r_out, a_end, a_start, 24)[1:-1]
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), outline), t)
        )
        # Crank arm one layer up, from the hub to the pin.
        arm_w = float(pin_diameter) + 4.0
        arm = [(0.0, -arm_w / 2), (a, -arm_w / 2), (a, arm_w / 2), (0.0, arm_w / 2)]
        self.add_operation(
            Extrusion(Polygon.from_points(Sketch(self.xy()), arm), t, 2 * t)
        )
        self.add_operation(
            Extrusion(Circle(Point(Sketch(self.xy()), a, 0.0), arm_w / 2), t, 2 * t)
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), arm_w / 2 + 2), t, 2 * t
            )
        )
        # Drive pin down through the wheel layer.
        self.add_operation(
            Extrusion(Circle(Point(Sketch(self.xy()), a, 0.0), rp), 0.0, t)
        )
        self.add_operation(
            Extrusion(
                Circle(Point(Sketch(self.xy()), 0.0, 0.0), float(bore) / 2.0),
                2 * t,
                cut=True,
            )
        )
        self.geometry, self.thickness = g, t
        _pivots(self, 2 * t, float(bore))
        self.add_anchor(make_anchor("pin", (a, 0.0, 0.0)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.paint(DRIVER_COLOR)


@part(
    category="Intermittent/Geneva",
    name="Geneva base",
    description="Base plate with the driver pivot at the origin and the wheel pivot at the centre distance on +X.",
)
class GenevaBase(Part):
    """Base plate of a Geneva drive.

    Args:
        center_distance: driver to wheel axis distance.
        wheel_radius: wheel outer radius (plate sizing).
        height: plate thickness.
        bore: pivot pin diameter.
    """

    def __init__(
        self,
        center_distance: Num(min=20, max=400, step=1) = 60,
        wheel_radius: Num(min=10, max=400, step=1) = 55,
        height: Num(min=2, max=30, step=1) = 5,
        bore: Num(min=1, max=30, step=0.5) = 6,
    ):
        c, r, h = float(center_distance), float(wheel_radius) + 6.0, float(height)
        pts = [(-r * 0.8, -r), (c + r, -r), (c + r, r), (-r * 0.8, r)]
        self.add_operation(Extrusion(Polygon.from_points(Sketch(self.xy()), pts), h))
        for x in (0.0, c):
            self.add_operation(
                Extrusion(
                    Circle(Point(Sketch(self.xy()), x, 0.0), float(bore) / 2.0),
                    h,
                    cut=True,
                )
            )
        driver = self.add_anchor(make_anchor("driver_top", (0.0, 0.0, h)))
        wheel = self.add_anchor(make_anchor("wheel_top", (c, 0.0, h)))
        self.add_interface(PivotTop(d=float(bore)), driver)
        self.add_interface(PivotTop(d=float(bore)), wheel)
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.paint(LINK_COLORS["ground"])


@assembly(
    category="Intermittent/Geneva",
    name="Geneva drive",
    description="External Geneva drive on a base: the driver angle input indexes the wheel 360/n per turn and dwells (locked) the rest of the turn.",
    configurations={
        "4-slot": dict(slots=4, center_distance=60),
        "6-slot": dict(slots=6, center_distance=60),
        "8-slot": dict(slots=8, center_distance=80),
    },
)
class GenevaDrive(Assembly):
    """Geneva drive: base, driver (revolute) and wheel (revolute, set by the
    Geneva law). ``set_pose(deg)`` turns the driver; ``wheel_angle_deg``.

    Args:
        driver_angle: driver rotation, degrees (0 = pin at the bottom of a slot).
        slots: wheel slot count.
        center_distance: axis distance.
        pin_diameter: drive pin diameter.
        thickness: wheel / locking disc thickness.
    """

    def __init__(
        self,
        driver_angle: Num(min=-720, max=720, step=1, unit="deg") = 0,
        slots: Num(min=3, max=18, step=1, integer=True, unit=None) = 6,
        center_distance: Num(min=20, max=400, step=1) = 60,
        pin_diameter: Num(min=1, max=30, step=0.5) = 5,
        thickness: Num(min=1, max=30, step=0.5) = 5,
    ):
        n, c = int(slots), float(center_distance)
        wheel = GenevaWheel(
            slots=n, center_distance=c, pin_diameter=pin_diameter, thickness=thickness
        )
        driver = GenevaDriver(
            slots=n, center_distance=c, pin_diameter=pin_diameter, thickness=thickness
        )
        base = GenevaBase(center_distance=c, wheel_radius=wheel.outer_radius)
        for p, name in ((base, "geneva_base"), (driver, "driver"), (wheel, "wheel")):
            p.name = StringParameter(value=name)
        self.slots = n
        self.ground(base)
        theta = math.radians(float(driver_angle))
        self.driver_joint = self.connect(
            driver.interface("bottom"), base.interface("driver_top"), angle=theta
        ).joint
        self.wheel_joint = self.connect(
            wheel.interface("bottom"),
            base.interface("wheel_top"),
            angle=geneva_wheel_angle(n, theta),
        ).joint
        self.wheel, self.driver, self.base = wheel, driver, base
        self.driver_angle = float(driver_angle)

    @property
    def wheel_angle_deg(self) -> float:
        return math.degrees(self.wheel_joint.angle.value)

    def set_pose(self, driver_angle_deg: float) -> None:
        """Turn the driver to ``driver_angle_deg``; the wheel indexes / dwells."""
        theta = math.radians(float(driver_angle_deg))
        self.driver_joint.set_angle(theta)
        self.wheel_joint.set_angle(geneva_wheel_angle(self.slots, theta))
        self.driver_angle = float(driver_angle_deg)
