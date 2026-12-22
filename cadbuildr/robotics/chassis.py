"""Chassis plates with a hole grid, and the 2-wheel + caster robot car.

``ChassisPlate`` frame: plate on ``z = 0..thickness`` centred on the origin,
+X forward. Holes on a ``pitch`` grid (M3 clearance by default) so brackets
bolt on anywhere; :meth:`ChassisPlate.site` turns any spot into a named
``PlaneFace`` mounting site (top or bottom) to ``connect`` a bracket to.

``RobotCar`` is the classic 2WD kit: plate, two TT (or N20) motors in their
brackets, two wheels on the motor shafts (revolute: ``wheel_angle`` spins
them), a ball caster whose height is computed so the plate rides level, an
optional HC-SR04 bumper and an optional ESP32 DevKit (``cadbuildr-electronics``).
"""

from __future__ import annotations

import math
from typing import Any, List, Literal, Optional, Tuple

from cadbuildr.foundation import (
    Assembly,
    Circle,
    Extrusion,
    Part,
    Point,
    Sketch,
    make_anchor,
)
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._geom import rounded_box, slot_z
from .motors import MotorMountBracket, N20Motor, TTMotor
from .sensors import HCSR04, SensorMountBracket
from .wheels import CASTER_BALLS, WHEELS, CasterBall, Wheel

__all__ = ["ChassisPlate", "RobotCar", "SiteError", "mount_board"]

ACRYLIC = "#d9e6f2"


class SiteError(ValueError):
    """A mounting site off the plate."""


@part(
    category="Chassis",
    name="Chassis plate",
    configurations={
        "2WD kit 150x110": dict(length=150, width=110, shape="rect"),
        "Round 120": dict(length=120, width=120, shape="round"),
    },
)
class ChassisPlate(Part):
    """Robot deck with a grid of mounting holes and two wire slots (our own
    design: every value is an input; the 10 mm / M3 grid matches common
    robot kits).

    Args:
        length: size along X (forward).
        width: size along Y.
        thickness: plate thickness.
        pitch: hole grid pitch.
        hole_d: hole diameter (3.2 = M3 clearance).
        shape: rectangle with rounded corners, or a round deck.
        wire_slots: cut two wire pass-through slots beside the centre line.
    """

    def __init__(
        self,
        length: Num(min=60, max=400, step=5) = 150,
        width: Num(min=60, max=400, step=5) = 110,
        thickness: Num(min=2, max=8, step=0.5) = 3,
        pitch: Num(min=5, max=30, step=0.5) = 10,
        hole_d: Num(min=2, max=6, step=0.1) = 3.2,
        shape: Literal["rect", "round"] = "rect",
        wire_slots: bool = True,
    ):
        L, W, t, p = float(length), float(width), float(thickness), float(pitch)
        if hole_d >= p - 1.5:
            raise ValueError(f"hole_d {hole_d} leaves no web at pitch {p}")
        if shape == "round":
            sk = Sketch(self.xy())
            self.add_operation(Extrusion(Circle(Point(sk, 0.0, 0.0), L / 2.0), t))
        else:
            rounded_box(self, 0.0, 0.0, L, W, min(10.0, W / 6.0), 0.0, t)
        self.length, self.width, self.thickness, self.pitch = L, W, t, p
        self.shape, self.hole_d = shape, float(hole_d)
        slots = (
            [((-L * 0.12, s * W * 0.18), (L * 0.12, s * W * 0.18)) for s in (-1, 1)]
            if wire_slots
            else []
        )
        self.grid = self._grid_points(slots)
        sk = Sketch(self.xy())
        circles = [Circle(Point(sk, x, y), hole_d / 2.0) for x, y in self.grid]
        if circles:
            self.add_operation(Extrusion(circles, t + 0.01, -0.01, cut=True))
        for a, b in slots:
            slot_z(self, a[0], a[1], b[0], b[1], 6.0, -0.01, t + 0.01)
        self.paint(ACRYLIC)
        top = self.add_anchor(make_anchor("top", (0.0, 0.0, t)))
        self.add_interface(PlaneFace(name="top"), top)
        bottom = self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="bottom"), bottom)

    def _grid_points(self, slots) -> List[Tuple[float, float]]:
        L, W, p = self.length, self.width, self.pitch
        edge = max(5.0, self.hole_d * 1.5)
        nx, ny = int((L - 2 * edge) // p), int((W - 2 * edge) // p)
        pts = []
        for i in range(nx + 1):
            for j in range(ny + 1):
                x, y = -nx * p / 2.0 + i * p, -ny * p / 2.0 + j * p
                if not self.contains(x, y, edge):
                    continue
                if any(_near_segment(x, y, a, b, 3.0 + self.hole_d) for a, b in slots):
                    continue
                pts.append((x, y))
        return pts

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        """Whether (x, y) is on the plate, at least ``margin`` from the edge."""
        if self.shape == "round":
            return math.hypot(x, y) <= self.length / 2.0 - margin
        return (
            abs(x) <= self.length / 2.0 - margin and abs(y) <= self.width / 2.0 - margin
        )

    def site(
        self,
        name: str,
        x: float,
        y: float,
        *,
        side: Literal["top", "bottom"] = "top",
        yaw_deg: float = 0.0,
    ):
        """A new ``PlaneFace`` mounting site at (x, y): +Z out of ``side``, +X
        turned ``yaw_deg`` from the plate's +X. Returns the interface node."""
        if not self.contains(x, y):
            raise SiteError(
                f"site '{name}' at ({x:g}, {y:g}) is off the {self.length:g} x {self.width:g} plate"
            )
        a = math.radians(yaw_deg)
        xa = (math.cos(a), math.sin(a), 0.0)
        if side == "top":
            anchor = make_anchor(
                name, (x, y, self.thickness), z_axis=(0, 0, 1), x_axis=xa
            )
        else:
            anchor = make_anchor(name, (x, y, 0.0), z_axis=(0, 0, -1), x_axis=xa)
        self.add_anchor(anchor)
        return self.add_interface(PlaneFace(name=name), anchor)

    def nearest_hole(self, x: float, y: float) -> Tuple[float, float]:
        """The grid hole closest to (x, y)."""
        return min(self.grid, key=lambda q: (q[0] - x) ** 2 + (q[1] - y) ** 2)


def _near_segment(x, y, a, b, r) -> bool:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy or 1.0)))
    return math.hypot(x - (ax + t * dx), y - (ay + t * dy)) < r


def mount_board(asm: Any, board: Any, site: Any, *, name: Optional[str] = None):
    """Seat a ``cadbuildr.electronics`` PCB assembly (``board.board`` with a
    ``bottom`` anchor) on a ``PlaneFace`` site: gives the board a ``bottom``
    PlaneFace interface (exposed on the PCB assembly) and connects it.

    Boards don't ship ``bottom`` / mounting-hole interfaces themselves; this
    adds them from outside.
    """
    inner = getattr(board, "board", None)
    if inner is None or not any(a.name.value == "bottom" for a in inner.anchors):
        raise TypeError(
            f"mount_board: {type(board).__name__} is not a cadbuildr.electronics PCB "
            "(needs .board with a 'bottom' anchor)"
        )
    names = [i.anchor.name.value for i in getattr(inner, "interfaces", [])]
    node = (
        inner.interface("bottom")
        if "bottom" in names
        else inner.add_interface(PlaneFace(name="pcb"), inner.anchor("bottom"))
    )
    exposed = [i.anchor.name.value for i in getattr(board, "interfaces", [])]
    outer = (
        board.interface("bottom")
        if "bottom" in exposed
        else board.expose(node, "bottom")
    )
    return asm.connect(outer, site, name=name)


BOARDS = ("none", "ESP32 DevKit")


@assembly(
    category="Chassis",
    name="Robot car (2WD + caster)",
    configurations={
        "TT kit": dict(wheel="TT 65x26", sensor=True, board="ESP32 DevKit"),
        "Bare chassis": dict(wheel="TT 65x26", sensor=False, board="none"),
        "N20 mini": dict(
            wheel="N20 43x19",
            length=110,
            width=80,
            caster="1/2 in",
            sensor=False,
            board="none",
            underslung=True,
        ),
    },
)
class RobotCar(Assembly):
    """Two-wheel differential-drive robot car with a rear ball caster.

    The plate is grounded; every other part is ``connect``-ed through its
    interfaces (bracket -> plate site, motor -> bracket, wheel -> motor shaft,
    caster -> plate underside, sensor -> bracket, board -> plate), so
    ``check()`` is clean. The caster height is computed so the plate rides
    level on the wheels.

    Args:
        wheel: drive wheels (TT or N20; the motor and brackets follow).
        length: plate length.
        width: plate width.
        caster: ball caster size.
        wheel_angle: rotation of both drive wheels (deg).
        sensor: HC-SR04 bumper on the front edge.
        board: controller board on the deck (needs cadbuildr-electronics).
        underslung: hang the motor brackets under the plate (small wheels).
    """

    def __init__(
        self,
        wheel: OneOf[WHEELS] = "TT 65x26",
        length: Num(min=80, max=300, step=5) = 150,
        width: Num(min=60, max=250, step=5) = 110,
        caster: OneOf[CASTER_BALLS] = "3/8 in",
        wheel_angle: Num(min=-360, max=360, step=5, unit="deg") = 0,
        sensor: bool = True,
        board: Literal["none", "ESP32 DevKit"] = "none",
        underslung: bool = False,
    ):
        spec = WHEELS[wheel]
        model = "TT" if spec["shaft"].startswith("TT") else "N20"
        L, W = float(length), float(width)
        plate = ChassisPlate(length=L, width=W)
        self.ground(plate)
        self.plate = plate
        bracket_t = 3.0
        axle_x = L / 2.0 - max(35.0, spec["d"] / 2.0 + 5.0)
        side_name = "bottom" if underslung else "top"
        self.wheels, self.motors, self.wheel_joints = {}, {}, {}
        for side, sign in (("left", 1.0), ("right", -1.0)):
            # d: world X of the bracket's +X; the motor body runs rearward
            # (motor +X = -X), so the bracket hand is the opposite of d.
            d = sign if not underslung else -sign
            yaw = 0.0 if d > 0 else 180.0
            hand = "right" if d > 0 else "left"
            br = MotorMountBracket(model=model, thickness=bracket_t, hand=hand)
            sx = axle_x - br.shaft_x * d  # the shaft lands on axle_x
            site = plate.site(
                f"motor_{side}",
                sx,
                sign * (W / 2.0 - bracket_t),
                side=side_name,
                yaw_deg=yaw,
            )
            self.connect(br.interface("base"), site)
            motor = TTMotor() if model == "TT" else N20Motor()
            self.connect(motor.interface("mount"), br.interface("motor"))
            w = Wheel(model=wheel)
            con = self.connect(
                w.interface("bore"),
                motor.interface("shaft"),
                angle=math.radians(wheel_angle),
            )
            self.wheels[side], self.motors[side], self.wheel_joints[side] = (
                w,
                motor,
                con.joint,
            )
        # Caster: ride height so the plate is level (ground under the wheels).
        h_b = br.axle_height
        need = spec["d"] / 2.0 + (h_b if underslung else -(plate.thickness + h_b))
        ball = CASTER_BALLS[caster]["ball_d"]
        if need < ball + 2.0:
            raise ValueError(
                f"{wheel} wheels leave {need:.1f} mm under the plate: too little for a "
                f"{caster} caster (min {ball + 2.0:.1f}); use underslung=True, a smaller "
                "ball or bigger wheels"
            )
        self.ride_height = need
        cs = plate.site("caster", -L / 2.0 + 15.0, 0.0, side="bottom")
        self.caster = CasterBall(ball=caster, height=round(need, 2))
        self.connect(self.caster.interface("top"), cs)
        if sensor:
            bs = plate.site("bumper", L / 2.0 - 2.5, 0.0)
            mount = SensorMountBracket(model="HC-SR04")
            self.connect(mount.interface("base"), bs)
            self.sensor = HCSR04()
            self.connect(self.sensor.interface("face"), mount.interface("sensor"))
        if board != "none":
            try:
                from cadbuildr.electronics.boards import ESP32DevKit
            except ImportError as exc:  # pragma: no cover - optional dependency
                raise ImportError(
                    "board='ESP32 DevKit' needs cadbuildr-electronics installed"
                ) from exc
            self.board = ESP32DevKit()
            site = plate.site("board", -L * 0.2, 0.0)
            mount_board(self, self.board, site, name="board")

    def set_wheel_angle(self, angle_deg: float) -> "RobotCar":
        """Spin both drive wheels to ``angle_deg``."""
        for j in self.wheel_joints.values():
            j.set_angle(math.radians(angle_deg))
        return self
