"""Power-unit pieces: reservoir tank, gear pump and electric motor envelopes
with real mounting interfaces, bell housing, coupling, suction strainer and
return filter envelopes.

Real interfaces:

* SAE J744 two-bolt pump flanges ``A`` (82-2: pilot 82.55 x 6.35, bolts
  106.4 apart, 11.1 holes) and ``B`` (101-2: pilot 101.6 x 9.65, bolts 146.0
  apart, 14.3 holes), keyed shafts 15.875 / 22.225 (:data:`~.tables.SAE_J744`);
* IEC 60072-1 B5 motor flanges FF165 / FF215 / FF265: flange P, PCD M,
  spigot N x T, 4 holes S, shaft D x E (:data:`~.tables.IEC_FLANGE`);
* threaded ports (:mod:`.ports`) on the pump, the reservoir lid and the
  return filter head.

Envelope bodies (``...Envelope``) are keep-outs of the size of typical
catalogue parts, listed under ``Estimated:`` in each docstring.
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, Optional, Tuple

from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import COLOURS, HydraulicPart, bom, rect_coords
from .errors import unknown
from .interfaces import (
    FootPlate,
    FootSeat,
    HubSeat,
    MotorFlange,
    MotorMount,
    PumpFlange,
    PumpMount,
    ShaftEnd,
    StudEnd,
)
from .ports import cut_port, port_spec
from .tables import IEC_FLANGE, MOTOR_KW, MOTOR_LENGTH, SAE_J744
from .threads import thread_spec

__all__ = [
    "BellHousing",
    "CouplingEnvelope",
    "ElectricMotorEnvelope",
    "GearPumpEnvelope",
    "ReservoirTank",
    "ReturnFilterEnvelope",
    "SuctionStrainerEnvelope",
    "pump_flow",
]

# Gear pump envelope (Estimated, SAE A / B group 2 / 3 gear pumps): body
# width x height, length = a + b x displacement, flange height, thickness,
# inlet / outlet BSPP ports, displacement range (cm3/rev).
_PUMP = {
    "A": dict(
        w=88.0,
        h=72.0,
        a=72.0,
        b=2.2,
        fh=62.0,
        ft=10.0,
        inlet="1/2",
        outlet="3/8",
        cc=(1.0, 28.0),
    ),
    "B": dict(
        w=112.0,
        h=96.0,
        a=92.0,
        b=1.4,
        fh=82.0,
        ft=12.0,
        inlet="1",
        outlet="3/4",
        cc=(8.0, 60.0),
    ),
}
_SAE_BOLT = {"A": "M10x1.5", "B": "M12x1.75"}
ESTIMATED_POWER = (
    "pump / motor / filter / strainer body sizes (typical catalogue parts), "
    "bell-housing wall, foot and lengths, coupling size"
)


def _sae(sae: Any) -> str:
    key = str(sae).upper().replace("SAE", "").replace(" ", "").replace("-2", "")
    key = {"82": "A", "101": "B"}.get(key, key)
    if key not in SAE_J744:
        raise unknown("SAE J744 flange", sae, list(SAE_J744))
    return key


def _iec(frame: Any) -> int:
    for k in IEC_FLANGE:
        if str(k) == str(frame).strip():
            return k
    raise unknown("IEC motor frame", frame, IEC_FLANGE)


def pump_flow(
    displacement_cc: float, rpm: float, volumetric_eff: float = 0.92
) -> float:
    """Pump flow (l/min) = displacement x speed x volumetric efficiency."""
    return round(
        float(displacement_cc) * float(rpm) * float(volumetric_eff) / 1000.0, 2
    )


@part(
    category="Hydraulics/Power unit",
    name="Gear pump envelope (SAE J744)",
    standard="SAE J744 two-bolt flange (82-2 'A' / 101-2 'B')",
    description="External gear pump keep-out with the real SAE J744 two-bolt flange (pilot, bolt holes), keyed shaft and BSPP inlet / outlet ports.",
    configurations={
        "SAE A, 5.5 cc": dict(sae="A", displacement_cc=5.5),
        "SAE A, 11 cc": dict(sae="A", displacement_cc=11),
        "SAE B, 25 cc": dict(sae="B", displacement_cc=25),
    },
    example={"sae": "A", "displacement_cc": 8},
)
class GearPumpEnvelope(HydraulicPart):
    """Gear pump (frame: flange face z = 0, body toward +Z, shaft toward -Z;
    ``flange`` = :class:`~.interfaces.PumpFlange`; ``inlet`` on -Y, ``outlet``
    on +Y (ISO 1179 BSPP)).

    Estimated: body, flange plate and ports (``ESTIMATED_POWER``).

    Args:
        sae: SAE J744 flange: A or B.
        displacement_cc: displacement, cm3/rev.
        rpm: drive speed (for ``flow_lpm``).
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(self, sae: OneOf[["A", "B"]] = "A", displacement_cc: Num(min=1, max=60, step=0.5) = 5.5,
                 rpm: Num(min=500, max=3600, step=50) = 1450):  # fmt: skip
        self._init_tracking()
        k = _sae(sae)
        pilot, pd, spacing, hole, shaft, sl = SAE_J744[k]
        p = _PUMP[k]
        cc = float(displacement_cc)
        if not (p["cc"][0] <= cc <= p["cc"][1]):
            raise ValueError(
                f"SAE {k} gear pump: displacement {cc:g} outside {p['cc'][0]:g} .. {p['cc'][1]:g} cm3"
            )
        ft = p["ft"]
        fw = spacing + 2.4 * hole
        # two-bolt flange: a slot-shaped plate (stadium) across the bolts
        r = p["fh"] / 2
        s = max(0.0, fw - p["fh"]) / 2
        self.prism([-s, -r, s, -r, s, r, -s, r], 0.0, ft, bulges=[0.0, 1.0, 0.0, 1.0],
                   area=2 * s * p["fh"] + math.pi * r * r)  # fmt: skip
        for sx in (-1, 1):
            self.disc(hole / 2, 0.0, ft, cx=sx * spacing / 2, cut=True)
        # pilot spigot and keyed shaft (toward -Z)
        self.tube(pilot / 2, 0.0, -pd, 0.0)
        self.tube(shaft / 2, 0.0, -pd - sl, -pd)
        key = shaft / 4
        self.box(
            -key / 2,
            key / 2,
            shaft / 2 - key / 2,
            shaft / 2,
            -pd - sl + 3.0,
            -pd - 3.0,
            cut=True,
        )
        L = p["a"] + p["b"] * cc
        coords, area = rect_coords(p["w"], p["h"])
        self.prism(coords, ft, ft + L, area=area)
        zp = ft + L / 2
        self.inlet_z = zp
        cut_port(
            self,
            "inlet",
            (0.0, -p["h"] / 2, zp),
            (0, -1, 0),
            "BSPP",
            p["inlet"],
            x=(0, 0, 1),
        )
        cut_port(
            self,
            "outlet",
            (0.0, p["h"] / 2, zp),
            (0, 1, 0),
            "BSPP",
            p["outlet"],
            x=(0, 0, 1),
        )
        self.add_interface(
            PumpFlange(sae=k),
            self.anchor_at("flange", (0, 0, 0), (0, 0, -1), (1, 0, 0)),
        )
        self.add_interface(
            ShaftEnd(d=shaft),
            self.anchor_at("shaft", (0, 0, -pd - sl), (0, 0, -1), (1, 0, 0)),
        )
        self.sae, self.displacement_cc, self.rpm = k, cc, float(rpm)
        self.flow_lpm = pump_flow(cc, rpm)
        self.length = ft + L
        self.estimated = [ESTIMATED_POWER]
        self.paint(COLOURS["aluminium"])

    def __bom__(self):
        return bom(self, designation=f"Gear pump SAE {self.sae} {self.displacement_cc:g} cm3/rev ({self.flow_lpm:g} l/min @ {self.rpm:g} rpm)",
                   category="Hydraulics/Power unit")  # fmt: skip


@part(
    category="Hydraulics/Power unit",
    name="Electric motor envelope (IEC B5)",
    standard="IEC 60072-1 (B5 flange FF165 / FF215 / FF265)",
    description="Flange motor keep-out with the real IEC B5 flange (spigot, PCD, 4 holes) and keyed shaft D x E.",
    configurations={
        "IEC 90 (1.5 kW)": dict(frame=90),
        "IEC 112 (4 kW)": dict(frame=112),
        "IEC 132 (7.5 kW)": dict(frame=132),
    },
)
class ElectricMotorEnvelope(HydraulicPart):
    """Motor (frame: flange face z = 0, shaft along +Z, body toward -Z;
    ``flange`` = :class:`~.interfaces.MotorFlange`, ``shaft`` = shaft end).

    IEC 60072-1: P, M, N, S, T, D, E. Estimated: body Ø 0.9 P, length per
    frame (typical 4-pole IE3 motors), flange 14 mm, terminal box.

    Args:
        frame: IEC frame size 90, 100, 112 or 132.
    """

    MATERIAL: ClassVar[str] = "cast iron"

    def __init__(self, frame: OneOf[list(IEC_FLANGE)] = 90):
        self._init_tracking()
        f = _iec(frame)
        code, P, M, N, S, T, D, E = IEC_FLANGE[f]
        L = MOTOR_LENGTH[f]
        self.tube(P / 2, 0.0, -14.0, 0.0)
        for i in range(4):
            a = math.radians(45 + 90 * i)
            self.disc(
                S / 2,
                -14.0,
                0.0,
                cx=M / 2 * math.cos(a),
                cy=M / 2 * math.sin(a),
                cut=True,
            )
        self.tube(N / 2, 0.0, 0.0, T)
        self.tube(D / 2, 0.0, T, E)
        key = D / 4
        self.box(-key / 2, key / 2, D / 2 - key / 2, D / 2, T + 3.0, E - 3.0, cut=True)
        self.tube(0.45 * P, 0.0, -L, -14.0)
        tb = 0.45 * P
        self.box(-0.25 * P, 0.25 * P, tb - 5.0, tb + 0.3 * P, -0.55 * L, -0.25 * L)
        self.add_interface(
            MotorFlange(iec=code),
            self.anchor_at("flange", (0, 0, 0), (0, 0, 1), (1, 0, 0)),
        )
        self.add_interface(
            ShaftEnd(d=float(D)),
            self.anchor_at("shaft", (0, 0, E), (0, 0, 1), (1, 0, 0)),
        )
        self.frame_size, self.flange_code, self.shaft_d, self.shaft_len = (
            f,
            code,
            float(D),
            float(E),
        )
        self.power_kw = MOTOR_KW[f]
        self.estimated = [
            ESTIMATED_POWER,
            "terminal box overlaps the body (volume approximate)",
        ]
        self.paint(COLOURS["paint_green"])

    def __bom__(self):
        return bom(self, designation=f"Electric motor IEC {self.frame_size} B5 {self.flange_code}, {self.power_kw:g} kW 4-pole",
                   category="Hydraulics/Power unit")  # fmt: skip


@part(
    category="Hydraulics/Power unit",
    name="Bell housing (IEC B5 / SAE J744)",
    standard="IEC 60072-1 (motor side) / SAE J744 (pump side)",
    description="Pump-motor bell housing: IEC B5 motor flange with spigot recess and PCD holes, hollow body, SAE J744 pilot bore with two tapped holes, mounting foot.",
    configurations={
        "IEC 90 / SAE A": dict(motor_frame=90, sae="A"),
        "IEC 112 / SAE B": dict(motor_frame=112, sae="B"),
    },
)
class BellHousing(HydraulicPart):
    """Bell housing (frame: motor face z = 0, pump face z = ``length``, +Z
    toward the pump; ``motor`` = :class:`~.interfaces.MotorMount`, ``pump``
    = :class:`~.interfaces.PumpMount`, ``foot`` = :class:`~.interfaces.FootPlate`
    under it, -Y).

    Length = motor shaft E + 12 mm coupling gap + pump shaft + pilot depth.
    Estimated: walls 8 mm, flanges 12 / 14 mm, foot; volume approximate
    (foot web overlaps the body).

    Args:
        motor_frame: IEC frame 90, 100, 112 or 132.
        sae: pump flange A or B.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(
        self, motor_frame: OneOf[list(IEC_FLANGE)] = 90, sae: OneOf[["A", "B"]] = "A"
    ):
        self._init_tracking()
        f = _iec(motor_frame)
        k = _sae(sae)
        code, P, M, N, S, T, D, E = IEC_FLANGE[f]
        pilot, pd, spacing, hole, shaft, sl = SAE_J744[k]
        Lb = E + 12.0 + sl + pd
        t1, t2 = 12.0, 14.0
        self.tube(P / 2, 0.0, 0.0, t1)
        self.disc(N / 2 + 0.05, 0.0, T + 0.5, cut=True)
        for i in range(4):
            a = math.radians(45 + 90 * i)
            self.disc(
                S / 2,
                T + 0.5,
                t1,
                cx=M / 2 * math.cos(a),
                cy=M / 2 * math.sin(a),
                cut=True,
            )
        r_out = N / 2 + 4.0
        r_in = r_out - 8.0
        self.disc(r_in, T + 0.5, t1, cut=True)
        self.tube(r_out, r_in, t1, Lb - t2)
        rp = max(spacing / 2 + hole + 6.0, pilot / 2 + 10.0)
        self.tube(rp, 0.0, Lb - t2, Lb)
        self.disc(pilot / 2 + 0.05, Lb - pd - 0.5, Lb, cut=True)
        self.disc(pilot / 2 - 6.0, Lb - t2, Lb - pd - 0.5, cut=True)
        bolt = thread_spec(_SAE_BOLT[k])
        for sx in (-1, 1):
            self.disc(
                bolt.minor_internal / 2,
                Lb - t2,
                Lb - pd - 0.5,
                cx=sx * spacing / 2,
                cut=True,
            )
        self.record_thread("pump", bolt, "internal", t2 - pd - 0.5)
        # foot: web + base plate under the body
        yb = P / 2 + 15.0
        fw = 0.8 * P
        self.box(-fw / 2, fw / 2, -yb, -yb + 15.0, 0.15 * Lb, 0.85 * Lb)
        self.box(-8.0, 8.0, -yb + 15.0, -r_out + 2.0, 0.15 * Lb, 0.85 * Lb)
        for sx in (-1, 1):
            self.disc(
                7.0,
                0.0,
                15.0,
                cx=sx * (fw / 2 - 15.0),
                pos=(0.0, -yb, Lb / 2),
                axis=(0, 1, 0),
                x_axis=(1, 0, 0),
                cut=True,
            )
        self.add_interface(
            MotorMount(iec=code),
            self.anchor_at("motor", (0, 0, 0), (0, 0, -1), (1, 0, 0)),
        )
        self.add_interface(
            PumpMount(sae=k), self.anchor_at("pump", (0, 0, Lb), (0, 0, 1), (1, 0, 0))
        )
        self.add_interface(
            FootPlate(style="bellhousing"),
            self.anchor_at("foot", (0, -yb, Lb / 2), (0, -1, 0), (0, 0, 1)),
        )
        self.length, self.foot_drop, self.sae, self.iec = Lb, yb, k, code
        self.estimated = [ESTIMATED_POWER, "volume approximate (foot web)"]
        self.paint(COLOURS["aluminium"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Bell housing {self.iec} / SAE {self.sae}",
            category="Hydraulics/Power unit",
        )


@part(
    category="Hydraulics/Power unit",
    name="Jaw coupling envelope",
    standard="(keep-out)",
    description="Keep-out of a jaw (spider) coupling joining the motor and pump shafts.",
    configurations={"24 / 15.875": dict(motor_d=24, pump_d=15.875, gap=12)},
)
class CouplingEnvelope(HydraulicPart):
    """Coupling keep-out (frame: motor shaft tip plane z = 0, +Z toward the
    pump; ``motor`` / ``pump`` = :class:`~.interfaces.HubSeat`).

    Estimated: OD 2.2 x the larger shaft + 10 mm, hub engagement 0.9 x
    shaft length.

    Args:
        motor_d: motor shaft diameter.
        pump_d: pump shaft diameter.
        gap: gap between the shaft tips.
        motor_len: motor shaft length.
        pump_len: pump shaft length.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, motor_d: float = 24.0, pump_d: float = 15.875, gap: float = 12.0,
                 motor_len: float = 50.0, pump_len: float = 31.75):  # fmt: skip
        self._init_tracking()
        od = 2.2 * max(motor_d, pump_d) + 10.0
        z0, z1 = -0.9 * motor_len, gap + 0.9 * pump_len
        self.tube(od / 2, 0.0, z0, z1)
        self.add_interface(
            HubSeat(d=float(motor_d)),
            self.anchor_at("motor", (0, 0, 0), (0, 0, -1), (1, 0, 0)),
        )
        self.add_interface(
            HubSeat(d=float(pump_d)),
            self.anchor_at("pump", (0, 0, gap), (0, 0, 1), (1, 0, 0)),
        )
        self.od, self.length = od, z1 - z0
        self.estimated = [ESTIMATED_POWER]
        self.paint(COLOURS["envelope"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Jaw coupling {self.od:.0f} mm (keep-out)",
            category="Hydraulics/Power unit",
        )


@part(
    category="Hydraulics/Power unit",
    name="Reservoir tank",
    standard="(design: oil volume 3-5 x pump flow per minute)",
    description="Welded steel reservoir: walls and bottom, lid plate with a suction port, return-filter hole and seats for the motor-pump group, the manifold, the return filter and the suction strainer.",
    configurations={"40 l": dict(volume_l=40), "100 l": dict(volume_l=100)},
)
class ReservoirTank(HydraulicPart):
    """Reservoir (frame: tank bottom on z = 0, lid top at ``height``).

    Seats (:class:`~.interfaces.FootSeat`) on the lid top: ``unit_seat``
    (bell-housing foot), ``manifold_seat``, ``filter_seat`` (with the bowl
    hole); ``strainer_seat`` under the lid below the suction port
    ``suction`` (BSPP, through the lid); ``breather`` port.

    Estimated: proportions L : W : H = 2 : 1.2 : 1 for the oil volume, 3 mm
    walls, 12 mm lid, seat positions.

    Args:
        volume_l: oil volume (litres) up to the lid.
        suction_port: BSPP size of the suction port.
        suction_at: (x, y) of the suction port on the lid (default: front left).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, volume_l: Num(min=10, max=400, step=5) = 40, suction_port: str = "1/2",
                 suction_at: Optional[Tuple[float, float]] = None):  # fmt: skip
        self._init_tracking()
        V = float(volume_l) * 1e6
        H = (V / 2.4) ** (1 / 3)
        L, W = 2.0 * H, 1.2 * H
        t, tl = 3.0, 12.0
        self.box(-L / 2, L / 2, -W / 2, W / 2, 0.0, t)
        for sx in (-1, 1):
            self.box(
                sx * L / 2 - (t if sx > 0 else 0),
                sx * L / 2 + (0 if sx > 0 else t),
                -W / 2,
                W / 2,
                t,
                H,
            )
        for sy in (-1, 1):
            self.box(
                -L / 2 + t,
                L / 2 - t,
                sy * W / 2 - (t if sy > 0 else 0),
                sy * W / 2 + (0 if sy > 0 else t),
                t,
                H,
            )
        Ht = H + tl
        self.box(-L / 2 - 10, L / 2 + 10, -W / 2 - 10, W / 2 + 10, H, Ht)
        self.height, self.length, self.width = Ht, L, W
        xs, ys = (
            (-0.30 * L, -0.15 * W)
            if suction_at is None
            else (float(suction_at[0]), float(suction_at[1]))
        )
        if not (abs(xs) < L / 2 - 60 and abs(ys) < W / 2 - 60):
            raise ValueError(
                f"ReservoirTank: suction_at {suction_at} too close to the walls"
            )
        boss = 16.0
        for bx, by, sz in ((xs, ys, suction_port), (0.40 * L, 0.30 * W, "3/4")):
            self.tube(
                port_spec("BSPP", sz).spot_face_d / 2 + 6.0,
                0.0,
                H - boss,
                H,
                pos=(bx, by, 0.0),
            )
        cut_port(
            self,
            "suction",
            (xs, ys, Ht),
            (0, 0, 1),
            "BSPP",
            suction_port,
            x=(1, 0, 0),
            passage_depth=tl + boss,
        )
        self.add_interface(
            FootSeat(style="strainer"),
            self.anchor_at("strainer_seat", (xs, ys, H - boss), (0, 0, -1), (1, 0, 0)),
        )
        cut_port(
            self,
            "breather",
            (0.40 * L, 0.30 * W, Ht),
            (0, 0, 1),
            "BSPP",
            "3/4",
            x=(1, 0, 0),
            passage_depth=tl + boss,
        )
        self.unit_seat_xy = (-0.10 * L, 0.15 * W)
        self.add_interface(
            FootSeat(style="bellhousing"),
            self.anchor_at(
                "unit_seat", (-0.10 * L, 0.15 * W, Ht), (0, 0, 1), (1, 0, 0)
            ),
        )
        self.add_interface(
            FootSeat(style="block"),
            self.anchor_at(
                "manifold_seat", (0.28 * L, -0.20 * W, Ht), (0, 0, 1), (1, 0, 0)
            ),
        )
        fx, fy = 0.28 * L, 0.25 * W
        self.disc(36.0, H, Ht, cx=fx, cy=fy, cut=True)
        self.add_interface(
            FootSeat(style="filter"),
            self.anchor_at("filter_seat", (fx, fy, Ht), (0, 0, 1), (1, 0, 0)),
        )
        self.volume_l = round(float(volume_l), 1)
        self.estimated = [
            "tank proportions, wall / lid thickness, port bosses, seat positions",
            "volume approximate (port passages run through the bosses)",
        ]
        self.paint(COLOURS["paint_blue"])

    def __bom__(self):
        return bom(self, designation=f"Reservoir {self.volume_l:g} l ({self.length:.0f} x {self.width:.0f} x {self.height:.0f})",
                   procurement="make", category="Hydraulics/Power unit")  # fmt: skip


@part(
    category="Hydraulics/Power unit",
    name="Suction strainer envelope",
    standard="(keep-out; 125 um wire-mesh strainer)",
    description="Suction strainer keep-out hanging under the reservoir lid below the suction port.",
    configurations={"G1/2": dict(port="1/2"), "G1": dict(port="1")},
)
class SuctionStrainerEnvelope(HydraulicPart):
    """Strainer (frame: top face z = 0, body toward -Z; ``top`` =
    :class:`~.interfaces.FootPlate` (+Z up out of the top)).

    Estimated: Ø 2.5 x port major + 40, length 3 x port major + 70.

    Args:
        port: BSPP connection size.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, port: OneOf[["3/8", "1/2", "3/4", "1", "1-1/4"]] = "1/2"):
        self._init_tracking()
        spec = thread_spec(f"G{port}")
        d = 2.5 * spec.major + 40.0
        L = 3.0 * spec.major + 70.0
        self.tube(spec.major / 2, spec.minor_external / 2 - 2.0, -12.0, 0.0)
        self.tube(d / 2, 0.0, -12.0 - L, -12.0)
        self.add_interface(
            FootPlate(style="strainer"),
            self.anchor_at("top", (0, 0, 0), (0, 0, 1), (1, 0, 0)),
        )
        self.port, self.diameter, self.length = port, d, L + 12.0
        self.estimated = [ESTIMATED_POWER]
        self.paint(COLOURS["envelope"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Suction strainer G{self.port} (keep-out)",
            category="Hydraulics/Power unit",
        )


@part(
    category="Hydraulics/Power unit",
    name="Return filter envelope (tank top)",
    standard="(keep-out; tank-top return filter)",
    description="Tank-top return filter keep-out: head with a real BSPP inlet port, mounting flange on the lid and the bowl hanging into the tank.",
    configurations={"G1/4 inlet": dict(inlet="1/4"), "G3/4 inlet": dict(inlet="3/4")},
)
class ReturnFilterEnvelope(HydraulicPart):
    """Return filter (frame: flange bottom on z = 0, head up, bowl down;
    ``flange`` = :class:`~.interfaces.FootPlate` (-Z), ``inlet`` = BSPP port
    on the head's -Y side, ``inlet_height`` above the flange bottom).

    Estimated: head 70 x 70 x 55, flange Ø 100, bowl Ø 64 x 180.

    Args:
        inlet: BSPP inlet size.
        inlet_height: inlet port centre above the flange bottom.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(self, inlet: OneOf[["1/4", "3/8", "1/2", "3/4", "1"]] = "1/4",
                 inlet_height: Num(min=12, max=55, step=0.5) = 35):  # fmt: skip
        self._init_tracking()
        self.tube(50.0, 0.0, 0.0, 8.0)
        self.box(-35, 35, -35, 35, 8.0, 63.0)
        self.tube(32.0, 0.0, -180.0, 0.0)
        cut_port(
            self,
            "inlet",
            (0.0, -35.0, float(inlet_height)),
            (0, -1, 0),
            "BSPP",
            inlet,
            x=(0, 0, 1),
        )
        self.add_interface(
            FootPlate(style="filter"),
            self.anchor_at("flange", (0, 0, 0), (0, 0, -1), (1, 0, 0)),
        )
        self.inlet = inlet
        self.estimated = [ESTIMATED_POWER]
        self.paint(COLOURS["envelope"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Return filter, tank top, G{self.inlet} inlet (keep-out)",
            category="Hydraulics/Power unit",
        )
