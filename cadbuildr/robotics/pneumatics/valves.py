"""Directional control valves (envelopes), sub-bases and manifolds.

ISO 5599-1 five-port valves, sizes 1 / 2 / 3. The valve itself is a
keep-out :class:`SolenoidValveEnvelope` (named so: the spool, coils and
pilot are not modelled) carrying the real interface: ``ValveFace`` on its
mounting face and the five functional ports on the sub-base it sits on.
:class:`ValveSubBase` and :class:`ValveManifold` are real parts: blocks
with the ISO 5599-1 seat on top (``ValveSeat``, four tapped T holes, five
orifices) and threaded side ports (``PortThread``: 1 supply, 2 / 4 work,
3 / 5 exhaust), so fittings and silencers ``connect`` to them.

ISO 5599-1:1989 Table 1 (sizes 1-3): L1 (min), LT (interface length),
W (min width), X, Y (min station pitch), T (bolt thread, depth >= 2 T),
orifice area. Sub-base side ports: G1/4 / G3/8 / G1/2 for sizes 1 / 2 / 3
(the usual ISO 5599 sub-base ports). Estimated: the bolt and orifice
positions on the seat (ISO 5599-1 Figure 1 is not reproduced), the
envelope height (0.9 Y + 20) and solenoid / pilot length (0.55 LT per
operator), sub-base height 0.8 Y and length LT + 2 x 1.5 T.
"""

from __future__ import annotations

import math
from typing import ClassVar

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._common import bom, int_key, pick
from ._geom import COLOURS, PneumaticPart, anchor_at, named, rounded_rect, slot_outline
from .interfaces import PortThread, ValveFace, ValveSeat
from .tables import ISO5599
from .threads import thread_spec

__all__ = [
    "FUNCTIONS",
    "SolenoidValveEnvelope",
    "ValveManifold",
    "ValveOnSubBase",
    "ValveSubBase",
]

FUNCTIONS = {
    "5/2 single solenoid": dict(operators=1, positions=2),
    "5/2 double solenoid": dict(operators=2, positions=2),
    "5/3 closed centre": dict(operators=2, positions=3),
    "5/3 exhaust centre": dict(operators=2, positions=3),
    "5/3 pressure centre": dict(operators=2, positions=3),
}


def _seat_layout(size: int):
    """Estimated bolt (x, y) and orifice (x, length) positions on the seat."""
    d = ISO5599[size]
    LT, X = d["LT"], d["X"]
    T = thread_spec(d["T"]).major
    bolts = [(sx * (d["L1"] - 1.5 * T), sy * X) for sx in (-1, 1) for sy in (-1, 1)]
    # five orifices along X: 3, 4? ISO order seen from port 1 side: 5 4 1 2 3
    pitch = (LT - 2 * T) / 5
    slots = [
        (k * pitch, "1" if k == 0 else {-2: "5", -1: "4", 1: "2", 2: "3"}[k])
        for k in (-2, -1, 0, 1, 2)
    ]
    # stadium 1.6 w long with the ISO orifice area: 1.385 w^2 = area
    return bolts, slots, math.sqrt(d["area"] / 1.385)


@part(
    category="Pneumatics/Valves",
    name="Solenoid valve envelope (ISO 5599-1)",
    standard="ISO 5599-1 sizes 1-3 (keep-out)",
    description="Keep-out envelope of a 5/2 or 5/3 solenoid valve on an ISO 5599-1 interface: body over LT plus one or two solenoid operators.",
    configurations={
        "Size 1 5/2 single": dict(size=1, function="5/2 single solenoid"),
        "Size 2 5/3 closed centre": dict(size=2, function="5/3 closed centre"),
    },
)
class SolenoidValveEnvelope(PneumaticPart):
    """Valve envelope. Frame: mounting face on z = 0 (``face``, +Z down out
    of it = -Z of the part), the valve above, length along X.

    Args:
        size: ISO 5599-1 size (1, 2, 3).
        function: 5/2 single / double solenoid, 5/3 closed / exhaust / pressure centre.
    """

    MATERIAL: ClassVar[str] = "die-cast aluminium"

    def __init__(
        self,
        size: OneOf[ISO5599] = 1,
        function: OneOf[FUNCTIONS] = "5/2 single solenoid",
    ):
        size = int_key(ISO5599, size, "ISO 5599-1 size")
        f = pick(FUNCTIONS, function, "valve function")
        d = ISO5599[size]
        self._init_tracking()
        W, LT, Y = d["Y"] - 1.0, d["LT"], d["Y"]
        H = 0.9 * Y + 20
        op = 0.55 * LT
        x0 = -LT / 2 - op
        x1 = LT / 2 + (op if f["operators"] == 2 else 0.25 * op)  # return spring cap
        self.box(-LT / 2, LT / 2, -W / 2, W / 2, 0.0, H)
        coil_h = 0.75 * H
        self.box(x0, -LT / 2, -0.4 * W, 0.4 * W, 0.1 * H, 0.1 * H + coil_h)
        self.box(
            LT / 2,
            x1,
            -0.4 * W,
            0.4 * W,
            0.1 * H,
            0.1 * H + (coil_h if f["operators"] == 2 else 0.6 * H),
        )
        face = anchor_at(self, "face", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(ValveFace(standard="ISO 5599-1", size=size), face)
        self.size, self.function, self.operators, self.positions = (
            size,
            function,
            f["operators"],
            f["positions"],
        )
        self.extent_x, self.height = (x0, x1), H
        self.paint(COLOURS["envelope"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Solenoid valve {self.function}, ISO 5599-1 size {self.size}",
            standard="ISO 5599-1",
            category="Pneumatics/Valves",
            mass_kg=None,
            procurement="buy",
        )


def _seat(p: PneumaticPart, size: int, cx: float, top: float, idx: str = ""):
    """ISO 5599-1 seat at x = cx on the top face z = top."""
    d = ISO5599[size]
    bolts, slots, w = _seat_layout(size)
    for i, (bx, by) in enumerate(bolts):
        a = anchor_at(
            p,
            f"seat{idx}_bolt_{i}",
            (cx + bx, by, top),
            z_axis=(0, 0, 1),
            x_axis=(1, 0, 0),
        )
        T = thread_spec(d["T"])
        p.threaded_port(a, d["T"], depth=2 * T.major)
        p.add_interface(
            ScrewHole(size=d["T"], depth=2 * T.major, thread=True),
            a,
            group=f"seat{idx}_bolts",
        )
    for x, _name in slots:  # orifices elongated across the seat (Y)
        coords, _b, area = slot_outline(w * 1.6, w, 0.0, 0.0)
        rot = []
        for k in range(0, len(coords), 2):
            rot += [cx + x + coords[k + 1], coords[k]]
        # swapping x / y mirrors the outline: flip the arc bulges
        p.prism(rot, top - 4.0, top, bulges=[-b for b in _b], area=area, cut=True)
    seat = anchor_at(p, f"seat{idx}", (cx, 0, top), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
    p.add_interface(ValveSeat(standard="ISO 5599-1", size=size), seat)


@part(
    category="Pneumatics/Valves",
    name="Valve sub-base (ISO 5599-1)",
    standard="ISO 5599-1",
    description="Single-station sub-base: ISO 5599-1 seat on top, side ports 2 / 4 (front) and 1 / 3 / 5 (back), two through mounting holes.",
    configurations={"Size 1": dict(size=1), "Size 2": dict(size=2)},
)
class ValveSubBase(PneumaticPart):
    """Single sub-base. Frame: bottom on z = 0, seat on the top face (seat
    centre over the origin), length along X; ports 2 / 4 on +Y, 1 / 3 / 5
    on -Y (``port_1`` .. ``port_5``, ``PortThread``).

    Args:
        size: ISO 5599-1 size (1, 2, 3).
    """

    MATERIAL: ClassVar[str] = "die-cast aluminium"

    def __init__(self, size: OneOf[ISO5599] = 1):
        size = int_key(ISO5599, size, "ISO 5599-1 size")
        d = ISO5599[size]
        self._init_tracking()
        T = thread_spec(d["T"]).major
        L, Wd, H = d["LT"] + 3 * T, d["Y"], round(0.8 * d["Y"], 1)
        coords, bulges, area = rounded_rect(L, Wd, 1.0)
        self.prism(coords, 0.0, H, bulges=bulges, area=area)
        _seat(self, size, 0.0, H)
        _side_ports(self, d, Wd, H, 0.0)
        for i, sx in enumerate((-1, 1)):
            a = anchor_at(
                self,
                f"mount_{i}",
                (sx * (L / 2 - 1.2 * T), 0, H),
                z_axis=(0, 0, 1),
                x_axis=(1, 0, 0),
            )
            cl = thread_spec(d["T"]).major + 1.0
            self.drill(a, cl / 2, H)
            self.add_interface(ScrewHole(size=d["T"], depth=H), a, group="mount")
        base = anchor_at(self, "base", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(PlaneFace(name="sub-base bottom"), base)
        self.size, self.length, self.height, self.port_thread = size, L, H, d["port"]
        self.paint(COLOURS["aluminium"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Sub-base ISO 5599-1 size {self.size}",
            category="Pneumatics/Valves",
        )


def _side_ports(p, d, Wd, H, cx, idx=""):
    port = d["port"]
    spec = thread_spec(port)
    zp = H / 2
    dx = 0.22 * d["LT"]
    for name, x, side in ((f"port{idx}_2", cx - dx, 1), (f"port{idx}_4", cx + dx, 1),
                          (f"port{idx}_1", cx, -1), (f"port{idx}_3", cx - 1.6 * dx, -1),
                          (f"port{idx}_5", cx + 1.6 * dx, -1)):  # fmt: skip
        if idx and name.endswith(("_1", "_3", "_5")):
            continue  # manifold: common 1 / 3 / 5 on the ends
        a = anchor_at(
            p, name, (x, side * Wd / 2, zp), z_axis=(0, side, 0), x_axis=(1, 0, 0)
        )
        p.threaded_port(a, port, depth=min(spec.port_depth(), 0.4 * Wd))
        p.add_interface(PortThread(thread=port, name=name.split("_")[-1]), a)


@part(
    category="Pneumatics/Valves",
    name="Valve manifold (ISO 5599-1)",
    standard="ISO 5599-1",
    description="Multi-station manifold bar: n ISO 5599-1 seats at pitch Y, per-station ports 2 / 4 on the front, common supply 1 and exhausts 3 / 5 on the end faces.",
    configurations={
        "Size 1 x 4": dict(size=1, stations=4),
        "Size 2 x 6": dict(size=2, stations=6),
    },
)
class ValveManifold(PneumaticPart):
    """Manifold. Frame: bottom on z = 0, station 0 seat centre on the
    origin, stations along +X at pitch Y; ``seat{i}``, ``port{i}_2`` /
    ``port{i}_4`` per station, ``port_1`` / ``port_3`` (-X end) and
    ``port_5`` (+X end) common ports.

    Args:
        size: ISO 5599-1 size.
        stations: number of valve stations (1 .. 16).
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(
        self,
        size: OneOf[ISO5599] = 1,
        stations: Num(min=1, max=16, step=1, integer=True) = 4,
    ):
        size = int_key(ISO5599, size, "ISO 5599-1 size")
        n = int(stations)
        if not 1 <= n <= 16:
            raise ValueError(f"ValveManifold: stations {n} outside 1 .. 16")
        d = ISO5599[size]
        self._init_tracking()
        Y = d["Y"]
        Wd, H = d["LT"] + 2 * thread_spec(d["T"]).major, round(0.8 * Y, 1)
        L = n * Y + 2 * 0.4 * Y
        x0 = -Y / 2 - 0.4 * Y
        # stations along X: the seat's long side runs across the bar (Y)
        self.box(x0, x0 + L, -Wd / 2, Wd / 2, 0.0, H)
        for i in range(n):
            _rot_seat(self, size, i * Y, H, str(i))
            spec = thread_spec(d["port"])
            for k, name in enumerate(("2", "4")):
                a = anchor_at(
                    self,
                    f"port{i}_{name}",
                    (i * Y + (k - 0.5) * 0.45 * Y, Wd / 2, H / 2),
                    z_axis=(0, 1, 0),
                    x_axis=(1, 0, 0),
                )
                self.threaded_port(a, d["port"], depth=min(spec.port_depth(), 0.3 * Wd))
                self.add_interface(PortThread(thread=d["port"], name=name), a)
        spec = thread_spec(d["port"])
        for name, x, sx, y in (
            ("port_1", x0, -1, 0.0),
            ("port_3", x0, -1, -0.3 * Wd),
            ("port_5", x0 + L, 1, -0.3 * Wd),
        ):
            a = anchor_at(
                self, name, (x, y, H / 2), z_axis=(sx, 0, 0), x_axis=(0, 0, 1)
            )
            self.threaded_port(a, d["port"], depth=min(spec.port_depth(), 0.3 * L))
            self.add_interface(PortThread(thread=d["port"], name=name[-1]), a)
        base = anchor_at(self, "base", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(PlaneFace(name="manifold bottom"), base)
        self.size, self.stations, self.pitch, self.length, self.height = (
            size,
            n,
            Y,
            L,
            H,
        )
        self.paint(COLOURS["aluminium"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Manifold ISO 5599-1 size {self.size} x {self.stations}",
            category="Pneumatics/Valves",
        )


def _rot_seat(p, size, cx, top, idx):
    """A seat whose long axis runs along part Y (manifold stations)."""
    d = ISO5599[size]
    bolts, slots, w = _seat_layout(size)
    T = thread_spec(d["T"])
    for i, (bx, by) in enumerate(bolts):
        a = anchor_at(
            p,
            f"seat{idx}_bolt_{i}",
            (cx + by, bx, top),
            z_axis=(0, 0, 1),
            x_axis=(1, 0, 0),
        )
        p.threaded_port(a, d["T"], depth=2 * T.major)
        p.add_interface(
            ScrewHole(size=d["T"], depth=2 * T.major, thread=True),
            a,
            group=f"seat{idx}_bolts",
        )
    for y, _name in slots:  # orifices elongated across the seat (X)
        coords, _b, area = slot_outline(w * 1.6, w, cx, y)
        p.prism(coords, top - 4.0, top, bulges=_b, area=area, cut=True)
    seat = anchor_at(p, f"seat{idx}", (cx, 0, top), z_axis=(0, 0, 1), x_axis=(0, 1, 0))
    p.add_interface(ValveSeat(standard="ISO 5599-1", size=size), seat)


@assembly(
    category="Pneumatics/Valves",
    name="Valve on sub-base",
    standard="ISO 5599-1",
    description="An ISO 5599-1 solenoid valve envelope on its single sub-base, with the five ports exposed.",
    configurations={"Size 1 5/2 double": dict(size=1, function="5/2 double solenoid")},
)
class ValveOnSubBase(Assembly):
    """Sub-base grounded, valve envelope connected on the seat; exposes
    ``port_1`` .. ``port_5`` and ``base``.

    Args:
        size: ISO 5599-1 size.
        function: valve function.
    """

    def __init__(
        self,
        size: OneOf[ISO5599] = 1,
        function: OneOf[FUNCTIONS] = "5/2 double solenoid",
    ):
        base = named(ValveSubBase(size=size), "sub_base")
        valve = named(SolenoidValveEnvelope(size=size, function=function), "valve")
        self.ground(base)
        self.connect(valve.interface("face"), base.interface("seat"))
        for k in "12345":
            self.expose(base.interface(f"port_{k}"), as_=f"port_{k}")
        self.expose(base.interface("base"), as_="base")
        self.sub_base, self.valve, self.size, self.function = (
            base,
            valve,
            base.size,
            function,
        )
