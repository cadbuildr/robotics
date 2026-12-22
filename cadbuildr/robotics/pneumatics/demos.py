"""Demo: a pneumatic pick-and-place axis, assembled only with ``connect``.

An ISO 15552 Ø32 cylinder on two MS1 feet drives a carriage through an
ISO 8140 rod clevis and clevis pin; the carriage carries a vertical
ISO 6432 Ø16 cylinder clamped by its nose nut. A 5/2 double-solenoid
ISO 5599-1 size 1 valve on its sub-base feeds the horizontal cylinder;
push-in elbows sit on the cylinder ports, straight connectors and
silencers on the sub-base. Everything is placed by interfaces; the front
foot closes a loop back to the base plate (checked by ``check()``).

``x_position`` / ``z_position`` are the two slider offsets (animate them
in the viewer). ``__checks__`` adds the payload check of the vertical
cylinder (lift force at pressure vs payload x g x dynamic factor) and
lists the tube runs (port to port; tube routing is not modelled).
"""

from __future__ import annotations

import math
from typing import ClassVar

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.interfaces import PivotHole, PlaneFace, ScrewHole
from cadbuildr.foundation.library import Num
from cadbuildr.robotics._library import assembly, part

from ._geom import COLOURS, PneumaticPart, anchor_at, named
from .cylinders import ISO15552Cylinder, NoseNut, RodNut, RoundCylinder
from .fittings import PushInFitting, Silencer
from .interfaces import CylinderMount, MountingFace
from .mountings import ClevisPin, FootMounting, RodClevis
from .tables import DSNU, HNC, ISO8140, ISO15552
from .threads import thread_spec
from .valves import ValveOnSubBase

__all__ = ["BasePlate", "CarriagePlate", "PickAndPlaceAxis"]

G = 9.81


@part(
    category="Pneumatics/Demo parts",
    name="Base plate",
    description="Aluminium tooling plate with PlaneFace pads for two cylinder feet and a valve sub-base, tapped M8 at the foot holes.",
)
class BasePlate(PneumaticPart):
    """Base plate, top face on z = 0. Anchors ``foot_rear`` /
    ``foot_front`` / ``valve`` (``PlaneFace``, +Z up) at the positions the
    caller gives (the demo computes them from the cylinder).

    Args:
        length: plate length (X).
        width: plate width (Y).
        thickness: plate thickness.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(
        self,
        length: Num(min=100, max=3000) = 500,
        width: Num(min=50, max=1000) = 200,
        thickness: Num(min=5, max=50) = 12,
        pads: dict | None = None,
    ):
        self._init_tracking()
        self.box(0.0, length, -width / 2, width / 2, -thickness, 0.0)
        for name, (x, y, xa, holes) in (pads or {}).items():
            a = anchor_at(self, name, (x, y, 0.0), z_axis=(0, 0, 1), x_axis=xa)
            self.add_interface(PlaneFace(name=name), a)
            for i, (hx, hy, size) in enumerate(holes):
                h = anchor_at(
                    self,
                    f"{name}_hole_{i}",
                    (hx, hy, 0.0),
                    z_axis=(0, 0, 1),
                    x_axis=(1, 0, 0),
                )
                self.threaded_port(
                    h, size, depth=min(1.5 * thread_spec(size).major, thickness)
                )
                self.add_interface(
                    ScrewHole(size=size, depth=thickness, thread=True),
                    h,
                    group=f"{name}_holes",
                )
        self.length, self.width, self.thickness = length, width, thickness
        self.paint(COLOURS["aluminium"])


@part(
    category="Pneumatics/Demo parts",
    name="Carriage plate",
    description="Carriage: a lug that pivots in an ISO 8140 rod clevis and a platform with the ISO 6432 nose hole for a vertical cylinder.",
)
class CarriagePlate(PneumaticPart):
    """Carriage. Frame: the clevis pin axis along Y through the origin, the
    lug in the XZ plane (CM thick along Y), the platform on top; ``pivot``
    (``PivotHole``) on the lug's +Y face, ``cylinder_seat``
    (``MountingFace``) on the platform top at the nose hole,
    ``nut_seat`` (``CylinderMount``) under it.

    Args:
        clevis_thread: rod thread of the clevis the lug fits (sets CK / CM).
        bore: ISO 6432 bore of the vertical cylinder.
        rise: pin axis to platform underside.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(
        self,
        clevis_thread: str = "M10x1.25",
        bore: int = 16,
        rise: Num(min=20, max=200) = 60,
    ):
        self._init_tracking()
        c = ISO8140[thread_spec(clevis_thread).designation]
        d = DSNU[bore]
        CM, CK = c["CM"] - 0.2, c["CK"]
        lug_w = 2.2 * CK
        t = 6.0
        plane = self.xz()  # u = x, v = z, extruded along -y
        self.box(-lug_w / 2, lug_w / 2, 0.0, rise, -CM / 2, CM / 2, plane=plane)
        self.disc(lug_w / 2, -CM / 2, CM / 2, plane=plane, track=False)
        self._track(math.pi * (lug_w / 2) ** 2 / 2 * CM)
        self.disc(CK / 2, -CM / 2, CM / 2, plane=plane, cut=True)
        px, py = 70.0, 60.0
        cx = 20.0  # nose hole ahead of the lug
        self.box(-px / 2 + cx, px / 2 + cx, -py / 2, py / 2, rise, rise + t)
        hole = anchor_at(
            self, "hole", (cx, 0, rise + t), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        self.drill(hole, (thread_spec(d["BE"]).major + 0.5) / 2, t)
        seat = anchor_at(
            self, "cylinder_seat", (cx, 0, rise + t), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        self.add_interface(MountingFace(standard="ISO 6432", size=bore), seat)
        nut = anchor_at(
            self, "nut_seat", (cx, 0, rise), z_axis=(0, 0, -1), x_axis=(1, 0, 0)
        )
        self.add_interface(CylinderMount(standard="ISO 6432", size=bore), nut)
        pv = anchor_at(
            self, "pivot", (0, CM / 2, 0), z_axis=(0, 1, 0), x_axis=(1, 0, 0)
        )
        self.add_interface(PivotHole(d=CK), pv)
        self.thickness, self.rise, self.nose_x = t, rise, cx
        self.paint(COLOURS["anodised"])


@assembly(
    category="Pneumatics/Demos",
    name="Pneumatic pick-and-place axis",
    description="ISO 15552 Ø32 horizontal axis on MS1 feet with a rod clevis carriage carrying an ISO 6432 Ø16 vertical cylinder, fed by an ISO 5599-1 5/2 valve with push-in fittings and silencers.",
    configurations={
        "Home": dict(x_position=0, z_position=0),
        "Pick": dict(x_position=200, z_position=50),
    },
    featured=True,
    example={"x_position": 100, "z_position": 25},
)
class PickAndPlaceAxis(Assembly):
    """Pick-and-place axis (base plate top on z = 0, travel along +X).

    Args:
        x_stroke: horizontal stroke (ISO 15552 Ø32).
        z_stroke: vertical stroke (ISO 6432 Ø16).
        x_position: horizontal slider offset 0 .. x_stroke.
        z_position: vertical slider offset 0 .. z_stroke.
        payload_kg: picked mass for the lift check.
        pressure_bar: supply pressure.
    """

    def __init__(
        self,
        x_stroke: Num(min=25, max=500, step=5) = 200,
        z_stroke: Num(min=10, max=100, step=5) = 50,
        x_position: Num(min=0, max=500, step=1) = 0,
        z_position: Num(min=0, max=100, step=1) = 0,
        payload_kg: Num(min=0, max=20, step=0.1) = 0.5,
        pressure_bar: Num(min=1, max=10, step=0.5, unit="bar") = 6,
    ):
        bore, vbore = 32, 16
        d, f = ISO15552[bore], HNC[bore]
        AU = f["AU"]
        xr = AU + 20.0  # rear cap face
        xf = xr + d["L8"] + float(x_stroke)
        valve_x, valve_y = xr + 60.0, 90.0
        pads = {
            "foot_rear": (
                xr - AU / 2,
                0.0,
                (0, 1, 0),
                [(xr - AU + f["AO"], sy * f["TR"] / 2, "M6") for sy in (-1, 1)],
            ),
            "foot_front": (
                xf + AU / 2,
                0.0,
                (0, -1, 0),
                [(xf + AU - f["AO"], sy * f["TR"] / 2, "M6") for sy in (-1, 1)],
            ),
            "valve": (valve_x, valve_y, (1, 0, 0), []),
        }
        length = xf + AU + 40.0
        plate = named(
            BasePlate(length=length, width=260, thickness=12, pads=pads), "base_plate"
        )
        self.ground(plate)
        foot_r = named(FootMounting(bore=bore), "foot_rear")
        foot_f = named(FootMounting(bore=bore), "foot_front")
        cyl = named(ISO15552Cylinder(bore=bore, stroke=x_stroke, stroke_position=x_position,
                                     pressure_bar=pressure_bar, mounting="fixed-free"), "x_cylinder")  # fmt: skip
        self.connect(foot_r.interface("base"), plate.interface("foot_rear"))
        self.connect(cyl.interface("rear_mount"), foot_r.interface("cylinder"))
        self.connect(foot_f.interface("cylinder"), cyl.interface("front_mount"))
        self.connect(
            foot_f.interface("base"), plate.interface("foot_front")
        )  # closes the loop

        clevis = named(RodClevis(thread=d["KK"]), "rod_clevis")
        self.connect(clevis.interface("rod"), cyl.interface("rod_end"))
        c = ISO8140[d["KK"]]
        pin = named(
            ClevisPin(d=c["CK"], grip=c["CL"], inner=(c["CL"] - c["CM"]) / 2),
            "clevis_pin",
        )
        self.connect(pin.interface("shoulder"), clevis.interface("pivot"))
        carriage = named(
            CarriagePlate(clevis_thread=d["KK"], bore=vbore, rise=60), "carriage"
        )
        self.connect(carriage.interface("pivot"), pin.interface("inner"))

        zc = named(RoundCylinder(bore=vbore, stroke=z_stroke, stroke_position=z_position,
                                 pressure_bar=pressure_bar, with_nut=False), "z_cylinder")  # fmt: skip
        self.connect(zc.interface("front_mount"), carriage.interface("cylinder_seat"))
        nut = named(NoseNut(bore=vbore), "z_nose_nut")
        self.connect(nut.interface("face"), carriage.interface("nut_seat"))
        tool = named(RodNut(thread=DSNU[vbore]["KK"]), "z_rod_nut")
        self.connect(tool.interface("face"), zc.interface("rod_end"))

        valve = named(ValveOnSubBase(size=1, function="5/2 double solenoid"), "valve")
        self.connect(valve.interface("base"), plate.interface("valve"))
        self.fittings = {}
        for port in ("port_rear", "port_front"):
            el = named(
                PushInFitting(kind="elbow", tube_od=6, thread=d["EE"]), f"elbow_{port}"
            )
            self.connect(el.interface("thread"), cyl.interface(port))
            self.fittings[port] = el
        for k in ("2", "4"):
            st = named(
                PushInFitting(kind="straight", tube_od=6, thread="G1/4"),
                f"connector_{k}",
            )
            self.connect(st.interface("thread"), valve.interface(f"port_{k}"))
            self.fittings[f"valve_{k}"] = st
        sup = named(
            PushInFitting(kind="straight", tube_od=8, thread="G1/4"), "supply_connector"
        )
        self.connect(sup.interface("thread"), valve.interface("port_1"))
        self.silencers = []
        for k in ("3", "5"):
            s = named(Silencer(thread="G1/4"), f"silencer_{k}")
            self.connect(s.interface("thread"), valve.interface(f"port_{k}"))
            self.silencers.append(s)

        self.x_cylinder, self.z_cylinder, self.valve, self.carriage = (
            cyl,
            zc,
            valve,
            carriage,
        )
        self.payload_kg, self.pressure_bar = float(payload_kg), float(pressure_bar)
        self.tube_runs = [
            {
                "from": "valve port 4",
                "to": "x_cylinder port_rear (extend)",
                "od": 6,
                "material": "PU",
            },
            {
                "from": "valve port 2",
                "to": "x_cylinder port_front (retract)",
                "od": 6,
                "material": "PU",
            },
            {"from": "supply", "to": "valve port 1", "od": 8, "material": "PU"},
        ]

    def __checks__(self):
        need = self.payload_kg * G * 2.0  # dynamic factor 2 for a vertical lift
        lift = self.z_cylinder.forces["retract_n"]  # rod down: lift on the annulus
        out = []
        if lift < need:
            out.append(
                {
                    "severity": "error",
                    "code": "pneumatics.payload",
                    "message": f"z cylinder lifts {lift:.0f} N on the annulus at {self.pressure_bar:g} bar < {need:.0f} N "
                    f"for {self.payload_kg:g} kg (x2 dynamic)",
                    "fix": "raise the pressure, reduce the payload or use a larger bore",
                }
            )
        else:
            out.append(
                {
                    "severity": "info",
                    "code": "pneumatics.payload",
                    "message": f"z cylinder lift {lift:.0f} N >= {need:.0f} N needed",
                }
            )
        runs = ", ".join(
            f"{r['from']} -> {r['to']} ({r['od']} mm {r['material']})"
            for r in self.tube_runs
        )
        out.append(
            {
                "severity": "info",
                "code": "pneumatics.tube_runs",
                "message": f"tube runs (not routed): {runs}",
            }
        )
        return out
