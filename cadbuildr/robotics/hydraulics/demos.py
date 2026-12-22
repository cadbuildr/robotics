"""Demo: a small hydraulic power unit driving an ISO 6020-2 cylinder.

Reservoir tank with an IEC 90 motor, bell housing and SAE A gear pump on
the lid (suction straight down through the lid to the strainer), a 2-station
CETOP 03 manifold with a double-solenoid valve envelope, a tank-top return
filter, and an ISO 6020-2 Ø32 cylinder fed through 24 degree cone (ISO 8434-1
L10) stud fittings: the cap side by a bent EN 10305-4 10 x 1.5 tube, the head
side by an EN 853 2SN -6 hose with crimped swivel fittings. Every component
is placed with ``connect`` on its interfaces except the reservoir and the
cylinder (grounded); every line is routed from the poses of the two fittings
it joins (:func:`manhattan_route`), and ``__checks__`` run the pressure,
velocity, bend-radius and buckling checks of the parts.
"""

from __future__ import annotations

import math
from typing import Any, List, Optional, Sequence, Tuple

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.compute_functions import tf_in_component
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly

from ._geom import dot, named, norm, v_add, v_mul, v_sub
from .cylinders import ISO6020Cylinder
from .errors import RoutingError
from .fittings import TubeFitting, end_dims
from .lines import BentTube, HoseAssembly, plan_route
from .power import (
    BellHousing,
    CouplingEnvelope,
    ElectricMotorEnvelope,
    GearPumpEnvelope,
    ReservoirTank,
    ReturnFilterEnvelope,
    SuctionStrainerEnvelope,
)
from .valves import ManifoldBlock, SolenoidValveEnvelope

__all__ = ["HydraulicPowerUnit", "manhattan_route", "world_pose"]

Vec = Tuple[float, float, float]


def world_pose(asm: Any, part: Any, anchor: str, with_x: bool = False):
    """(position, +Z axis[, +X axis]) of ``part``'s anchor in ``asm``'s frame."""
    t, q = tf_in_component(part.anchor(anchor).frame, asm)
    w, x, y, z = q
    zax = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    xax = (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y))
    out = (tuple(float(v) for v in t), tuple(float(v) for v in zax))
    return out + (tuple(float(v) for v in xax),) if with_x else out


def _clean(pts: List[Vec]) -> List[Vec]:
    out: List[Vec] = []
    for p in pts:
        if out and norm(v_sub(p, out[-1])) < 1e-6:
            continue
        out.append(p)
    i = 1
    while i < len(out) - 1:
        a, b, c = out[i - 1], out[i], out[i + 1]
        u, v = v_sub(b, a), v_sub(c, b)
        if (
            norm(u) > 0
            and norm(v) > 0
            and abs(dot(u, v) / (norm(u) * norm(v)) - 1.0) < 1e-9
        ):
            out.pop(i)
            continue
        i += 1
    return out


def manhattan_route(a: Vec, da: Vec, b: Vec, db: Vec, radius: float, lead: float,
                    orders: Sequence[str] = ("zyx", "zxy", "yzx", "xzy", "yxz", "xyz")) -> List[Vec]:  # fmt: skip
    """An axis-aligned route from ``a`` (leaving along ``da``) to ``b``
    (arriving against ``db``): a ``lead`` straight out of each end, then
    one move per axis, in the first axis order (and lead multiple) whose
    legs all fit the bends of ``radius``. :class:`~.errors.RoutingError` when none does.
    """
    ab = v_sub(b, a)
    if (
        norm(ab) > 1e-6
        and dot(da, db) < -1 + 1e-9
        and abs(dot(ab, da) - norm(ab)) < 1e-6
    ):
        return [a, b]  # coaxial, facing: a straight line
    last: Optional[Exception] = None
    for ka, kb in (
        (1, 1),
        (1, 2),
        (2, 1),
        (2, 2),
        (1, 3),
        (3, 1),
        (3, 3),
        (1, 4),
        (4, 1),
        (4, 4),
    ):
        a1 = v_add(a, v_mul(da, lead * ka))
        b1 = v_add(b, v_mul(db, lead * kb))
        for order in orders:
            pts = [a, a1]
            cur = list(a1)
            for ax in order:
                k = "xyz".index(ax)
                cur[k] = b1[k]
                pts.append(tuple(cur))
            pts += [b1, b]
            pts = _clean(pts)
            try:
                plan_route(pts, radius)
            except RoutingError as exc:
                last = exc
                continue
            if (
                dot(v_sub(pts[1], pts[0]), da) <= 0
                or dot(v_sub(pts[-2], pts[-1]), db) <= 0
            ):
                continue
            return pts
    raise RoutingError(f"no axis-aligned route from {a} to {b} at R{radius:g}: {last}")


@assembly(
    category="Hydraulics/Demos",
    name="Hydraulic power unit + cylinder",
    standard="ISO 4401-03, ISO 8434-1, EN 853, ISO 6020-2, SAE J744, IEC 60072-1",
    description="40 l power unit (IEC 90 motor, SAE A gear pump, CETOP 03 manifold + valve, return filter, suction strainer) driving an ISO 6020-2 cylinder through a 24 deg cone tube and a 2SN hose; pressure / velocity / bend / buckling checks.",
    configurations={
        "default": dict(),
        "cylinder extended": dict(stroke_position=200),
        "100 bar, 8 cc pump": dict(pressure_bar=100, displacement_cc=8),
    },
    featured=True,
    example={"stroke_position": 100},
)
class HydraulicPowerUnit(Assembly):
    """Hydraulic power unit demo (frame: tank bottom centre on the origin,
    lid up +Z, motor-pump axis along +X; the cylinder lies in front of the
    tank (-Y) along +X with its ports up).

    Args:
        pressure_bar: system pressure (relief setting) for the checks.
        displacement_cc: SAE A gear pump displacement (cm3/rev, 1450 rpm).
        stroke: cylinder stroke.
        stroke_position: cylinder rod position.
        safety: factor on the system pressure for the rating checks.
    """

    def __init__(
        self,
        pressure_bar: Num(min=10, max=250, step=5, unit="bar") = 140,
        displacement_cc: Num(min=1, max=11, step=0.5) = 5.5,
        stroke: Num(min=50, max=500, step=10) = 200,
        stroke_position: Num(min=0, max=500, step=1) = 0,
        safety: Num(min=1, max=3, step=0.05) = 1.25,
    ):
        p, sf = float(pressure_bar), float(safety)
        # -- power pack ------------------------------------------------------
        motor = named(ElectricMotorEnvelope(90), "motor")
        bell = named(BellHousing(90, "A"), "bell_housing")
        pump = named(GearPumpEnvelope("A", displacement_cc), "pump")
        q = pump.flow_lpm
        # pump inlet position above the lid (reservoir frame) decides the
        # suction port position: bell foot at the unit seat.
        tank0 = ReservoirTank(40)
        tank = named(
            ReservoirTank(40, suction_at=self._suction_xy(tank0, bell, pump)),
            "reservoir",
        )
        self.ground(tank)
        self.connect(bell.interface("foot"), tank.interface("unit_seat"))
        self.connect(motor.interface("flange"), bell.interface("motor"))
        self.connect(pump.interface("flange"), bell.interface("pump"))
        coup = named(
            CouplingEnvelope(motor.shaft_d, 15.875, 12.0, motor.shaft_len, 31.75),
            "coupling",
        )
        self.connect(coup.interface("motor"), motor.interface("shaft"))
        strainer = named(SuctionStrainerEnvelope("1/2"), "suction_strainer")
        self.connect(strainer.interface("top"), tank.interface("strainer_seat"))
        # -- valve station ---------------------------------------------------
        man = named(ManifoldBlock("03", 2, "BSPP"), "manifold")
        filt = named(
            ReturnFilterEnvelope("1/4", inlet_height=man.z_low), "return_filter"
        )
        self.connect(filt.interface("flange"), tank.interface("filter_seat"))
        self.connect(man.interface("base"), tank.interface("manifold_seat"))
        valve = named(SolenoidValveEnvelope("03", 2), "valve")
        self.connect(valve.interface("face"), man.interface("seat_1"))
        # -- fittings on the power pack and the manifold ----------------------
        f = {}

        def stud_fitting(key, part_, port, size="L10", stud_size=None, opened=""):
            fit = named(
                TubeFitting("24DEG", size, "stud", "BSPP", stud_size, open_ends=opened),
                f"fitting_{key}",
            )
            self.connect(fit.interface("stud"), part_.interface(port))
            f[key] = fit
            return fit

        stud_fitting("pump_in", pump, "inlet", "L15", "1/2")
        stud_fitting("lid_suction", tank, "suction", "L15", "1/2")
        stud_fitting("pump_out", pump, "outlet", "L10", "3/8")
        stud_fitting("man_P", man, "port_P")
        stud_fitting("man_T", man, "port_T")
        stud_fitting("man_A", man, "port_A1", opened="a")
        stud_fitting("man_B", man, "port_B1")
        stud_fitting("filter_in", filt, "inlet")
        # -- cylinder: in front of the tank, its head port under fitting A so
        # the hose needs a single bend --------------------------------------
        cyl = named(
            ISO6020Cylinder(32, 22, stroke, stroke_position, "MS2", pressure_bar=p),
            "cylinder",
        )
        pa, _ = world_pose(self, f["man_A"].body, "a")
        x0 = pa[0] - cyl.layout["head_port"]
        self.ground(
            cyl,
            at=(x0, -tank.width / 2 - 260.0, 40.0),
            z_axis=(1, 0, 0),
            x_axis=(0, 1, 0),
        )
        stud_fitting("cyl_cap", cyl.cap, "port")
        stud_fitting("cyl_head", cyl.head, "port", opened="a")
        # -- lines -----------------------------------------------------------
        self.lines = {}
        self._tube(
            "suction", f["pump_in"], f["lid_suction"], 15, 1.5, q, "suction", p, sf
        )
        self._tube("pressure", f["pump_out"], f["man_P"], 10, 1.5, q, "pressure", p, sf)
        self._tube("return", f["man_T"], f["filter_in"], 10, 1.0, q, "return", p, sf)
        z_clear = man.height + valve.height + tank.height + 40.0
        self._tube(
            "cylinder_cap",
            f["man_B"],
            f["cyl_cap"],
            10,
            1.5,
            q,
            "pressure",
            p,
            sf,
            z_clear=z_clear,
        )
        self._hose(
            "cylinder_head", f["man_A"], f["cyl_head"], "2SN", 6, "L10", q, p, sf
        )
        self.reservoir, self.motor, self.bell_housing, self.pump = (
            tank,
            motor,
            bell,
            pump,
        )
        self.coupling, self.strainer, self.return_filter = coup, strainer, filt
        self.manifold, self.valve, self.cylinder, self.fittings = man, valve, cyl, f
        self.pressure_bar, self.flow_lpm = p, q
        # cylinder speed at pump flow (extend / retract), mm/s
        fc = cyl.forces
        self.cylinder_speed_mm_s = {
            "extend": round(q * 1e6 / 60.0 / fc["area_piston_mm2"], 1),
            "retract": round(q * 1e6 / 60.0 / fc["area_annulus_mm2"], 1),
        }

    # -- helpers --------------------------------------------------------------
    @staticmethod
    def _suction_xy(tank: ReservoirTank, bell: BellHousing, pump: GearPumpEnvelope):
        """(x, y) under the pump inlet when the bell foot sits on the unit seat."""
        sx, sy = tank.unit_seat_xy
        # bell foot anchor at bell (0, -yb, Lb / 2); bell +Z -> world +X
        x_pump_face = sx + bell.length / 2
        return (x_pump_face + pump.inlet_z, sy)

    def _socket(self, fit: TubeFitting, end: str = "a", with_x: bool = False):
        body = fit.body
        name = f"{end}_tube" if body.system == "24DEG" else end
        return world_pose(self, body, name, with_x)

    def _tube(self, key, fa, fb, od, wall, q, line, p, sf, z_clear=None):
        pa, da, xa = self._socket(fa, with_x=True)
        pb, db = self._socket(fb)
        stop_a = fa.body.end.extra["stop"]
        stop_b = fb.body.end.extra["stop"]
        a = v_sub(pa, v_mul(da, stop_a))
        b = v_sub(pb, v_mul(db, stop_b))
        R = 2.5 * od
        lead = R + stop_a + 5.0
        if z_clear is None:
            pts = manhattan_route(a, da, b, db, R, lead=lead)
        else:  # up to a clearance height, across, down
            a1 = v_add(a, v_mul(da, lead))
            b1 = v_add(b, v_mul(db, lead))
            pts = _clean([a, a1, (a1[0], a1[1], z_clear), (a1[0], b1[1], z_clear),
                          (b1[0], b1[1], z_clear), b1, b])  # fmt: skip
            plan_route(pts, R)
        tube = named(
            BentTube(od, wall, pts, R, "E235", p, sf, q, line, a_x=xa), f"tube_{key}"
        )
        self.connect(tube.interface("a"), fa.interface("a"))
        self.lines[key] = tube
        return tube

    def _hose(self, key, fa, fb, hose, dash, size, q, p, sf):
        from .lines import HoseStem, hose_spec

        pa, da, xa = world_pose(self, fa.body, "a", True)
        pb, db = world_pose(self, fb.body, "a")
        stem = HoseStem(hose, dash, "24DEG", size)
        inset = (
            stem.length - 2.0 - (stem.ferrule_length - 3.0)
        )  # sealing plane -> hose end
        a = v_add(pa, v_mul(da, inset))
        b = v_add(pb, v_mul(db, inset))
        R = float(hose_spec(hose, dash)["min_bend_radius"]) * 1.1
        corner = (a[0], b[1], a[2])  # da = -Y, db = +Z: one bend
        pts = _clean([a, corner, b])
        if len(pts) != 3 or abs(a[0] - b[0]) > 1e-6:
            pts = manhattan_route(a, da, b, db, R, lead=R + 10.0)
        ha = named(
            HoseAssembly(
                hose, dash, "24DEG", size, pts, R, p, sf, q, "pressure", a_x=xa
            ),
            f"hose_{key}",
        )
        self.connect(ha.interface("a"), fa.interface("a"))
        self.lines[key] = ha
        return ha

    def __bom__(self):
        return {
            "designation": f"Hydraulic power unit {self.pressure_bar:g} bar, {self.flow_lpm:g} l/min",
            "explode": True,
        }
