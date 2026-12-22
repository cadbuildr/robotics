"""Cylinder mountings and rod-end attachments (ISO 15552 accessories).

Every mounting carries :class:`~.interfaces.MountingFace` on the face that
meets the cylinder (+Z toward the cylinder), so
``asm.connect(foot.interface("cylinder"), cylinder.interface("front_mount"))``
places it on the TG pattern; rod attachments carry
:class:`~.interfaces.RodEndSocket` and connect to the cylinder's
``rod_end``. Pivots use foundation ``PivotHole`` / ``PivotPin`` (revolute)
with :class:`ClevisPin`; trunnion pins use
:class:`~.interfaces.TrunnionPin` / :class:`~.interfaces.TrunnionBearing`.

Dimensions: :mod:`.tables` (Festo DSBG accessories; ISO 8140 / ISO 8139).
"""

from __future__ import annotations

import math
from typing import ClassVar, Literal, Optional

from cadbuildr.foundation.interfaces import PivotHole, PivotPin, PlaneFace, ScrewHole
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._common import bom, int_key, pick
from ._geom import COLOURS, PneumaticPart, anchor_at, rounded_rect
from .interfaces import MountingFace, RodEndSocket, TrunnionBearing, TrunnionPin
from .tables import FNC, HNC, ISO8139, ISO8140, ISO15552, LNZG, SNC, SNCL, ZNCF
from .threads import thread_spec

__all__ = [
    "ClevisPin",
    "FlangeMounting",
    "FootMounting",
    "RodClevis",
    "RodEye",
    "SphericalBushing",
    "SwivelFlange",
    "TrunnionFlange",
    "TrunnionSupport",
]

# ISO 273 medium clearance holes for the mounting screws.
_CLEAR = {"M5": 5.5, "M6": 6.6, "M8": 9.0, "M10": 11.0, "M12": 13.5, "M16": 17.5}
# DIN 974-1 counterbores for ISO 4762 heads (diameter, depth).
_CBORE = {
    "M5": (10.0, 5.4),
    "M6": (11.0, 6.4),
    "M8": (15.0, 8.6),
    "M10": (18.0, 10.6),
    "M12": (20.0, 12.6),
}


def _mount_face(p, bore, standard="ISO 15552"):
    a = anchor_at(p, "cylinder", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
    p.add_interface(MountingFace(standard=standard, size=bore), a)


def _tg_holes(p, bore, top_z, depth):
    """Clearance holes (ISO 273 medium) for the four RT cylinder screws on
    the TG pattern, drilled from the face at ``top_z`` (+Z) ``depth`` deep;
    a ``ScrewHole`` each (group ``cylinder_screws``)."""
    d = ISO15552[bore]
    g = d["TG"] / 2
    for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
        a = anchor_at(
            p, f"screw_{i}", (sx * g, sy * g, top_z), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        p.drill(a, _CLEAR[d["RT"]] / 2, depth)
        p.add_interface(
            ScrewHole(size=d["RT"], depth=depth), a, group="cylinder_screws"
        )


@part(
    category="Pneumatics/Mountings",
    name="Foot mounting (ISO 15552 MS1)",
    standard="ISO 15552 MS1 (Festo HNC)",
    description="Bent steel foot bracket on the end-cap TG pattern; two base holes AB at TR across, axis height AH.",
    configurations={"Ø32": dict(bore=32), "Ø63": dict(bore=63), "Ø125": dict(bore=125)},
)
class FootMounting(PneumaticPart):
    """Foot mounting. Frame: cylinder-side face on z = 0 (``cylinder``,
    +Z toward the cylinder, the cylinder axis on the origin); the foot runs
    AU outward (-Z), its base on y = -AH.

    Festo HNC (ISO 15552 MS1) datasheet: AB, AH, AO, AT, AU, TR, US;
    mass 144 g (Ø32) .. 1902 g (Ø125) per HNC, which is a pair of feet
    (``datasheet_mass_g`` is per foot). Estimated: inner bend radius = AT;
    upright height to US / 2 above the axis; centre hole B + 1 mm for the
    spigot.

    Args:
        bore: cylinder bore.
    """

    MATERIAL: ClassVar[str] = "galvanised steel"

    def __init__(self, bore: OneOf[HNC] = 32):
        bore = int_key(HNC, bore, "ISO 15552 bore")
        m, d = HNC[bore], ISO15552[bore]
        self._init_tracking()
        AT, AH, AU, US = m["AT"], m["AH"], m["AU"], m["US"]
        ri, ro = AT, 2 * AT
        y_top = US / 2
        b = math.tan(math.radians(90) / 4)
        # L section in the yz plane (u = y, v = z), extruded along x.
        coords = [
            y_top, 0.0, -AH + ro, 0.0, -AH, -ro, -AH, -AU, -AH + AT, -AU,
            -AH + AT, -AT - ri, -AH + AT + ri, -AT, y_top, -AT,
        ]  # fmt: skip
        bulges = [0.0, b, 0.0, 0.0, 0.0, -b, 0.0, 0.0]
        area = (
            AT * (y_top + AH)
            + AT * (AU - AT)
            - (1 - math.pi / 4) * ro * ro
            + (1 - math.pi / 4) * ri * ri
        )
        self.prism(coords, -US / 2, US / 2, bulges=bulges, area=area, plane=self.yz())
        centre = anchor_at(
            self, "centre", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        self.drill(centre, (d["B"] + 1) / 2, AT)
        _tg_holes(self, bore, 0.0, AT)
        for i, sx in enumerate((-1, 1)):
            a = anchor_at(self, f"base_hole_{i}", (sx * m["TR"] / 2, -AH + AT, -AU + m["AO"]),
                          z_axis=(0, 1, 0), x_axis=(1, 0, 0))  # fmt: skip
            self.drill(a, m["AB"] / 2, AT)
            self.add_interface(
                ScrewHole(
                    size=f"M{int(m['AB'] - 1)}" if m["AB"] < 12 else None, depth=AT
                ),
                a,
                group="base",
            )
        _mount_face(self, bore)
        base = anchor_at(
            self, "base", (0, -AH, -AU / 2), z_axis=(0, -1, 0), x_axis=(1, 0, 0)
        )
        self.add_interface(PlaneFace(name="foot base"), base)
        self.bore, self.axis_height, self.datasheet_mass_g = bore, AH, m["mass"] / 2
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Foot mounting ISO 15552 MS1 Ø{self.bore}",
            part_number=f"HNC-{self.bore}",
            vendors=[{"vendor": "Festo", "sku": f"HNC-{self.bore}"}],
            category="Pneumatics/Mountings",
        )


@part(
    category="Pneumatics/Mountings",
    name="Flange mounting (ISO 15552 MF1/MF2)",
    standard="ISO 15552 MF1 / MF2 (Festo FNC)",
    description="Rectangular steel flange on the end-cap TG pattern with four FB frame holes on TF x R.",
    configurations={"Ø32": dict(bore=32), "Ø80": dict(bore=80)},
)
class FlangeMounting(PneumaticPart):
    """Flange mounting. Frame: cylinder-side face on z = 0 (``cylinder``),
    outer face (``frame``) on z = -MF.

    Festo FNC datasheet: E, FB (H13), MF, R, TF, UF; mass 221 g (Ø32) ..
    3775 g (Ø125). Estimated: 0.1 E corner radius; DIN 974-1 counterbores
    for the ISO 4762 cylinder screws on the outer face; centre bore B + 1.

    Args:
        bore: cylinder bore.
    """

    MATERIAL: ClassVar[str] = "galvanised steel"

    def __init__(self, bore: OneOf[FNC] = 32):
        bore = int_key(FNC, bore, "ISO 15552 bore")
        m, d = FNC[bore], ISO15552[bore]
        self._init_tracking()
        coords, bulges, area = rounded_rect(m["UF"], m["E"], 0.1 * m["E"])
        self.prism(coords, -m["MF"], 0.0, bulges=bulges, area=area)
        self.disc((d["B"] + 1) / 2, -m["MF"], 0.0, cut=True)
        # cylinder screws from the outer face (counterbored)
        g = d["TG"] / 2
        cd, ch = _CBORE[d["RT"]]
        ch = min(ch, 0.6 * m["MF"])
        for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
            top = anchor_at(
                self,
                f"screw_{i}",
                (sx * g, sy * g, -m["MF"]),
                z_axis=(0, 0, -1),
                x_axis=(1, 0, 0),
            )
            self.drill(top, cd / 2, ch)
            floor = anchor_at(
                self,
                f"screw_{i}_floor",
                (sx * g, sy * g, -m["MF"] + ch),
                z_axis=(0, 0, -1),
                x_axis=(1, 0, 0),
            )
            self.drill(floor, _CLEAR[d["RT"]] / 2, m["MF"] - ch)
            self.add_interface(
                ScrewHole(size=d["RT"], depth=m["MF"] - ch),
                floor,
                group="cylinder_screws",
            )
        for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
            a = anchor_at(
                self,
                f"frame_hole_{i}",
                (sx * m["TF"] / 2, sy * m["R"] / 2, 0.0),
                z_axis=(0, 0, 1),
                x_axis=(1, 0, 0),
            )
            self.drill(a, m["FB"] / 2, m["MF"])
            self.add_interface(
                ScrewHole(size=f"M{int(round(m['FB'] - 1))}", depth=m["MF"]),
                a,
                group="frame",
            )
        _mount_face(self, bore)
        frame = anchor_at(
            self, "frame", (0, 0, -m["MF"]), z_axis=(0, 0, -1), x_axis=(1, 0, 0)
        )
        self.add_interface(PlaneFace(name="flange"), frame)
        self.bore, self.thickness, self.datasheet_mass_g = bore, m["MF"], m["mass"]
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Flange mounting ISO 15552 MF1 Ø{self.bore}",
            part_number=f"FNC-{self.bore}",
            vendors=[{"vendor": "Festo", "sku": f"FNC-{self.bore}"}],
            category="Pneumatics/Mountings",
        )


@part(
    category="Pneumatics/Mountings",
    name="Swivel flange (ISO 15552 MP2 clevis / MP4 eye)",
    standard="ISO 15552 MP2 / MP4 (Festo SNC / SNCL)",
    description="Rear swivel flange: E square plate on the TG pattern with a double-lug clevis (MP2) or a single eye (MP4) at FL behind the cap.",
    configurations={
        "Clevis Ø32": dict(bore=32, kind="clevis"),
        "Eye Ø50": dict(bore=50, kind="eye"),
    },
)
class SwivelFlange(PneumaticPart):
    """Swivel flange. Frame: cylinder-side face on z = 0 (``cylinder``), the
    pivot axis along X at z = -FL; ``pivot`` (``PivotHole``) on the +X
    outer lug face.

    Festo SNC (MP2): CG slot, CP width, EK pin, FL, L, SR; SNCL (MP4): CD,
    EW, FL, L, MR; masses 93 g / 71 g (Ø32) die-cast aluminium.
    Estimated: plate thickness max(FL - L, 0.4 FL); lug end radius SR / MR
    about the pivot (the lug end is SR / MR behind the pin, not L).

    Args:
        bore: cylinder bore.
        kind: ``clevis`` (MP2, double lug) or ``eye`` (MP4, single lug).
    """

    MATERIAL: ClassVar[str] = "die-cast aluminium"

    def __init__(
        self, bore: OneOf[SNC] = 32, kind: Literal["clevis", "eye"] = "clevis"
    ):
        bore = int_key(SNC, bore, "ISO 15552 bore")
        if kind not in ("clevis", "eye"):
            raise ValueError(
                f"SwivelFlange: kind must be 'clevis' or 'eye', got {kind!r}"
            )
        m = SNC[bore] if kind == "clevis" else SNCL[bore]
        d = ISO15552[bore]
        self._init_tracking()
        E, FL, L = d["E"], m["FL"], m["L"]
        t = round(max(FL - L, 0.4 * FL), 2)
        coords, bulges, area = rounded_rect(E, E, 0.06 * E)
        self.prism(coords, -t, 0.0, bulges=bulges, area=area)
        _tg_holes(self, bore, 0.0, t)
        R = m["SR"] if kind == "clevis" else m["MR"]
        pin = m["EK"] if kind == "clevis" else m["CD"]
        if kind == "clevis":
            lugs = [(m["CG"] / 2, m["CP"] / 2), (-m["CP"] / 2, -m["CG"] / 2)]
        else:
            lugs = [(-m["EW"] / 2, m["EW"] / 2)]
        plane = self.yz()
        for x0, x1 in lugs:
            self.box(-R, R, -FL, -t, x0, x1, plane=plane)
            self.disc(R, x0, x1, cx=0.0, cy=-FL, plane=plane, track=False)
            self._track(math.pi * R * R / 2 * (x1 - x0))
            self.disc(pin / 2, x0, x1, cx=0.0, cy=-FL, plane=plane, cut=True)
        x_out = lugs[0][1]
        a = anchor_at(
            self, "pivot", (x_out, 0, -FL), z_axis=(1, 0, 0), x_axis=(0, 0, -1)
        )
        self.add_interface(PivotHole(d=pin), a)
        _mount_face(self, bore)
        self.bore, self.kind, self.pin_d, self.pivot_distance = bore, kind, pin, FL
        self.width = m["CP"] if kind == "clevis" else m["EW"]
        self.datasheet_mass_g = m["mass"]
        self.paint(COLOURS["aluminium"])

    def __bom__(self):
        sku = ("SNC-" if self.kind == "clevis" else "SNCL-") + str(self.bore)
        return bom(
            self,
            designation=f"Swivel flange ISO 15552 {'MP2' if self.kind == 'clevis' else 'MP4'} Ø{self.bore}",
            part_number=sku,
            vendors=[{"vendor": "Festo", "sku": sku}],
            category="Pneumatics/Mountings",
        )


@part(
    category="Pneumatics/Mountings",
    name="Trunnion flange (ISO 15552 MT4 style)",
    standard="ISO 15552 (Festo ZNCF)",
    description="Flange on the end-cap TG pattern with two trunnion pins TD (e9) across C2.",
    configurations={"Ø32": dict(bore=32), "Ø63": dict(bore=63)},
)
class TrunnionFlange(PneumaticPart):
    """Trunnion flange. Frame: cylinder-side face on z = 0, the pin axis
    along X at z = -TK / 2; ``pin_pos`` / ``pin_neg`` (``TrunnionPin``) at
    the pin shoulders (+Z along each pin, outward).

    Festo ZNCF: C2, TD (e9), TK, TM, US; mass 150 g (Ø32) stainless casting.
    Estimated: body TM x US, pins (C2 - TM) / 2 long (ZNCF TL is the
    bearing length on the pin).

    Args:
        bore: cylinder bore.
    """

    MATERIAL: ClassVar[str] = "stainless steel"

    def __init__(self, bore: OneOf[ZNCF] = 32):
        bore = int_key(ZNCF, bore, "ISO 15552 bore")
        m, d = ZNCF[bore], ISO15552[bore]
        self._init_tracking()
        TM, US, TK, TD = m["TM"], m["US"], m["TK"], m["TD"]
        coords, bulges, area = rounded_rect(TM, US, 0.08 * US)
        self.prism(coords, -TK, 0.0, bulges=bulges, area=area)
        self.disc((d["B"] + 1) / 2, -TK, 0.0, cut=True)
        _tg_holes(self, bore, 0.0, TK)
        pl = (m["C2"] - TM) / 2
        plane = self.yz()
        for name, x0, x1, nx in (
            ("pin_pos", TM / 2, TM / 2 + pl, 1),
            ("pin_neg", -TM / 2 - pl, -TM / 2, -1),
        ):
            self.disc(TD / 2, x0, x1, cx=0.0, cy=-TK / 2, plane=plane)
            a = anchor_at(
                self,
                name,
                (nx * TM / 2, 0, -TK / 2),
                z_axis=(nx, 0, 0),
                x_axis=(0, 0, -1),
            )
            self.add_interface(TrunnionPin(d=TD), a)
        _mount_face(self, bore)
        self.bore, self.pin_d, self.datasheet_mass_g = bore, TD, m["mass"]
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Trunnion flange Ø{self.bore}",
            part_number=f"ZNCF-{self.bore}",
            vendors=[{"vendor": "Festo", "sku": f"ZNCF-{self.bore}"}],
            category="Pneumatics/Mountings",
        )


@part(
    category="Pneumatics/Mountings",
    name="Trunnion support",
    standard="Festo LNZG",
    description="Aluminium bearing block for a trunnion pin: plain bore CR, two counterbored HB base holes at TH.",
    configurations={"TD 12 (Ø32)": dict(pin_d=12), "TD 20 (Ø63/80)": dict(pin_d=20)},
)
class TrunnionSupport(PneumaticPart):
    """Trunnion support (one of a pair). Frame: base on z = 0, the bore
    along Y at height NH, ``bearing`` (``TrunnionBearing``) on the +Y
    inner face.

    Festo LNZG: CR (D11), DA / KE counterbore, FK, FN, HB, NH, TH, UL;
    mass 83 g (TD 12). Estimated: boss radius FK about the bore axis, base
    height H1.

    Args:
        pin_d: trunnion pin diameter (12, 16, 20, 25).
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(self, pin_d: OneOf[LNZG] = 12):
        pin_d = int_key(LNZG, pin_d, "trunnion pin diameter")
        m = LNZG[pin_d]
        self._init_tracking()
        UL, FN, H1, NH, FK = m["UL"], m["FN"], m["H1"], m["NH"], m["FK"]
        # base plate (x along UL, y along FN, z up)
        self.box(-UL / 2, UL / 2, -FN / 2, FN / 2, 0.0, H1)
        # boss: rectangle 2 FK wide from H1 to NH + half disc radius FK at NH
        plane = self.xz()  # u = x, v = z; extruded along -y .. +y
        self.box(-FK, FK, H1, NH, -FN / 2, FN / 2, plane=plane)
        self.disc(FK, -FN / 2, FN / 2, cx=0.0, cy=NH, plane=plane, track=False)
        self._track(math.pi * FK * FK / 2 * FN)
        self.disc(m["CR"] / 2, -FN / 2, FN / 2, cx=0.0, cy=NH, plane=plane, cut=True)
        for i, sx in enumerate((-1, 1)):
            a = anchor_at(
                self,
                f"hole_{i}",
                (sx * m["TH"] / 2, 0, H1),
                z_axis=(0, 0, 1),
                x_axis=(1, 0, 0),
            )
            self.drill(a, m["DA"] / 2, m["KE"])
            b = anchor_at(
                self,
                f"hole_{i}_floor",
                (sx * m["TH"] / 2, 0, H1 - m["KE"]),
                z_axis=(0, 0, 1),
                x_axis=(1, 0, 0),
            )
            self.drill(b, m["HB"] / 2, H1 - m["KE"])
            self.add_interface(
                ScrewHole(size=f"M{int(round(m['HB'] - 0.6))}", depth=H1 - m["KE"]),
                b,
                group="base",
            )
        brg = anchor_at(
            self, "bearing", (0, FN / 2, NH), z_axis=(0, 1, 0), x_axis=(1, 0, 0)
        )
        self.add_interface(TrunnionBearing(d=pin_d), brg)
        base = anchor_at(self, "base", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(PlaneFace(name="base"), base)
        self.pin_d, self.axis_height, self.datasheet_mass_g = pin_d, NH, m["mass"]
        self.paint(COLOURS["anodised"])

    def __bom__(self):
        sku = {12: "LNZG-32", 16: "LNZG-40/50", 20: "LNZG-63/80", 25: "LNZG-100/125"}[
            self.pin_d
        ]
        return bom(
            self,
            designation=f"Trunnion support TD{self.pin_d}",
            part_number=sku,
            vendors=[{"vendor": "Festo", "sku": sku}],
            category="Pneumatics/Mountings",
        )


@part(
    category="Pneumatics/Rod attachments",
    name="Rod clevis (ISO 8140)",
    standard="ISO 8140 (AP2)",
    description="Fork rod clevis with female KK thread AV deep, slot CM, pin bore CK at CE.",
    configurations={
        "M10x1.25 (Ø32)": dict(thread="M10x1.25"),
        "M16x1.5 (Ø50/63)": dict(thread="M16x1.5"),
    },
)
class RodClevis(PneumaticPart):
    """Rod clevis. Frame: thread face on z = 0 (``rod``, +Z toward the rod
    = -Z of the part), the fork toward +Z, pin axis along X at z = CE;
    ``pivot`` (``PivotHole``) on the +X fork face.

    ISO 8140:2018 Table 1: AV, CK (H9), CE, CL, CM, LE, ER. Estimated:
    square CL x CL body, fork end rounded with CL / 2 (<= ER max).

    Args:
        thread: rod thread KK.
    """

    MATERIAL: ClassVar[str] = "galvanised steel"

    def __init__(self, thread: OneOf[ISO8140] = "M10x1.25"):
        m = pick(ISO8140, thread_spec(thread).designation, "ISO 8140 rod thread")
        self._init_tracking()
        CL, CE, CM, LE, CK = m["CL"], m["CE"], m["CM"], m["LE"], m["CK"]
        R = CL / 2
        self.box(-CL / 2, CL / 2, -CL / 2, CL / 2, 0.0, CE)
        plane = self.yz()
        self.disc(R, -CL / 2, CL / 2, cx=0.0, cy=CE, plane=plane, track=False)
        self._track(math.pi * R * R / 2 * CL)
        # fork slot: CM wide (x), from the slot bottom CE - LE to the end
        z_bot = CE - LE
        self.box(-CM / 2, CM / 2, -CL, CL, z_bot, CE + R + 1, cut=True, track=False)
        self._track(-(CM * CL * (CE - z_bot) + math.pi * R * R / 2 * CM))
        self.disc(
            CK / 2, -CL / 2, CL / 2, cx=0.0, cy=CE, plane=plane, cut=True, track=False
        )
        self._track(-math.pi * (CK / 2) ** 2 * (CL - CM))
        face = anchor_at(self, "rod", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.threaded_port(
            face, thread_spec(thread).designation, depth=min(m["AV"], z_bot)
        )
        self.add_interface(RodEndSocket(thread=thread_spec(thread).designation), face)
        a = anchor_at(
            self, "pivot", (CL / 2, 0, CE), z_axis=(1, 0, 0), x_axis=(0, 0, 1)
        )
        self.add_interface(PivotHole(d=CK), a)
        self.thread, self.pin_d, self.pin_distance, self.width = (
            thread_spec(thread).designation,
            CK,
            CE,
            CL,
        )
        self.slot = CM
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Rod clevis ISO 8140 {self.thread}",
            standard="ISO 8140",
            vendors=[
                {
                    "vendor": "Festo",
                    "sku": f"SG-{self.thread.replace('.', ',').upper()}",
                }
            ],
            category="Pneumatics/Rod attachments",
        )


# Spherical inner ring of the ISO 8139 rod eye. Estimated: sphere diameter
# 1.6 CN, outer housing ring OD 2 ER (max), housing width 0.75 EN.
def _ball_d(cn: float) -> float:
    return round(1.6 * cn, 2)


@part(
    category="Pneumatics/Rod attachments",
    name="Spherical bushing (rod eye insert)",
    description="Spherical plain inner ring of a rod eye: truncated sphere EN wide with bore CN.",
    configurations={"M10x1.25 eye": dict(thread="M10x1.25")},
)
class SphericalBushing(PneumaticPart):
    """Spherical inner ring. Frame: centre on the origin, bore along +Z;
    ``bore`` (``PivotHole``) on the +Z face.

    ISO 8139: CN (H9), EN (h12). Estimated: sphere diameter 1.6 CN.

    Args:
        thread: rod thread of the eye it belongs to.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, thread: OneOf[ISO8139] = "M10x1.25"):
        m = pick(ISO8139, thread_spec(thread).designation, "ISO 8139 rod thread")
        self._init_tracking()
        Rb, a, r = _ball_d(m["CN"]) / 2, m["EN"] / 2, m["CN"] / 2
        if a >= Rb:
            a = 0.95 * Rb
        rf = math.sqrt(Rb * Rb - a * a)
        sweep = 2 * math.degrees(math.asin(a / Rb))
        bulge = math.tan(math.radians(sweep) / 4)
        from cadbuildr.foundation import (
            Axis,
            CompactPolygon,
            Lathe,
            Line,
            Point,
            Sketch,
        )

        s = Sketch(self.xz())
        # (r, z): bore wall up, across the top, down the sphere arc (convex
        # outward, counter-clockwise seen in this order), back along bottom.
        coords = [r, -a, rf, -a, rf, a, r, a]
        shape = CompactPolygon(s, coords, [0.0, bulge, 0.0, 0.0])
        self.add_operation(Lathe(shape, Axis(Line(s.origin, Point(s, 0, 1)))))
        zone = math.pi * (2 * a * Rb * Rb - 2 * a**3 / 3)
        self._track(zone - math.pi * r * r * 2 * a)
        top = anchor_at(self, "bore", (0, 0, a), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
        self.add_interface(PivotHole(d=m["CN"]), top)
        centre = anchor_at(
            self, "centre", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        self.add_interface(PivotPin(d=round(2 * Rb, 2)), centre)
        self.ball_d, self.width, self.bore_d = 2 * Rb, 2 * a, m["CN"]
        self.paint(COLOURS["chrome"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Spherical bushing d{self.bore_d:g}",
            procurement="buy",
            category="Pneumatics/Rod attachments",
        )


@part(
    category="Pneumatics/Rod attachments",
    name="Rod eye (ISO 8139)",
    standard="ISO 8139",
    description="Rod end spherical eye housing: threaded shank with female KK (AX deep) and the eye ring around the spherical bushing at CE.",
    configurations={
        "M10x1.25 (Ø32)": dict(thread="M10x1.25"),
        "M20x1.5 (Ø80/100)": dict(thread="M20x1.5"),
    },
)
class RodEye(PneumaticPart):
    """Rod eye housing. Frame: thread face on z = 0 (``rod``), eye centre
    at z = CE with the bore along X; ``seat`` (``PivotHole`` sized to the
    bushing sphere) on the eye centre for :class:`SphericalBushing`;
    tilt +/- 4 deg (ISO 8139).

    ISO 8139:1991 Table 1: CN, EN, CE, ER (max), LE (min), AX (min).
    Estimated: shank diameter 1.5 x KK major, housing ring OD 2 ER and width
    0.75 EN, sphere seat 1.6 CN.

    Args:
        thread: rod thread KK.
    """

    MATERIAL: ClassVar[str] = "galvanised steel"

    def __init__(self, thread: OneOf[ISO8139] = "M10x1.25"):
        spec = thread_spec(thread)
        m = pick(ISO8139, spec.designation, "ISO 8139 rod thread")
        self._init_tracking()
        CE, ER = m["CE"], m["ER"]
        ds = 1.5 * spec.major
        w = 0.75 * m["EN"]
        z_neck = CE - math.sqrt(max(ER * ER - (ds / 2) ** 2, 0.0))
        self.lathe([(0, 0), (ds / 2, 0), (ds / 2, z_neck), (0, z_neck)])
        plane = self.yz()
        Rb = _ball_d(m["CN"]) / 2
        self.disc(ER, -w / 2, w / 2, cx=0.0, cy=CE, plane=plane, track=False)
        # ring = disc minus the overlap with the shank top (a circle segment band)
        self._track(math.pi * ER * ER * w)
        self.disc(Rb, -w / 2, w / 2, cx=0.0, cy=CE, plane=plane, cut=True)
        face = anchor_at(self, "rod", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.threaded_port(face, spec.designation, depth=m["AX"])
        self.add_interface(RodEndSocket(thread=spec.designation), face)
        seat = anchor_at(self, "seat", (0, 0, CE), z_axis=(1, 0, 0), x_axis=(0, 0, 1))
        self.add_interface(PivotHole(d=round(2 * Rb, 2)), seat)
        self.thread, self.pin_d, self.pin_distance, self.width = (
            spec.designation,
            m["CN"],
            CE,
            m["EN"],
        )
        self.tilt_deg = 4.0
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Rod eye ISO 8139 {self.thread}",
            standard="ISO 8139",
            vendors=[
                {
                    "vendor": "Festo",
                    "sku": f"SGS-{self.thread.replace('.', ',').upper()}",
                }
            ],
            category="Pneumatics/Rod attachments",
        )


@part(
    category="Pneumatics/Rod attachments",
    name="Clevis pin",
    standard="ISO 2341 B style",
    description="Headed clevis pin with a retaining-clip groove; the pivot of clevis / eye joints.",
    configurations={"d10 x 20": dict(d=10, grip=20), "d16 x 32": dict(d=16, grip=32)},
)
class ClevisPin(PneumaticPart):
    """Clevis pin. Frame: under-head shoulder on z = 0 (``shoulder``,
    ``PivotPin``: +Z along the pin), the shank to z = grip + clip land.

    Estimated: head diameter 1.6 d, head height 0.3 d, DIN 6799 clip groove
    0.1 d deep, 0.12 d wide, 0.15 d past the grip.

    Args:
        d: pin diameter.
        grip: clamped length (clevis outer width).
        inner: distance from the shoulder to the face of an inner link
            (adds a second ``PivotPin``, ``inner``).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(
        self,
        d: Num(min=3, max=40) = 10,
        grip: Num(min=3, max=200) = 20,
        inner: Optional[float] = None,
    ):
        self._init_tracking()
        d, grip = float(d), float(grip)
        kh, dk = 0.3 * d, 1.6 * d
        gz, gw, gd = grip + 0.15 * d, 0.12 * d, 0.1 * d
        L = gz + gw + 0.25 * d
        c = 0.1 * d
        self.lathe([(0, -kh), (dk / 2, -kh), (dk / 2, 0), (d / 2, 0), (d / 2, gz), (d / 2 - gd, gz),
                    (d / 2 - gd, gz + gw), (d / 2, gz + gw), (d / 2, L - c), (d / 2 - c, L), (0, L)])  # fmt: skip
        sh = anchor_at(self, "shoulder", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
        self.add_interface(PivotPin(d=d), sh)
        if (
            inner is not None
        ):  # a second pivot (the inner link of a clevis), ``inner`` from the shoulder
            if not 0 < float(inner) < grip:
                raise ValueError(
                    f"ClevisPin: inner {inner} outside the grip 0 .. {grip}"
                )
            ia = anchor_at(
                self, "inner", (0, 0, float(inner)), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
            )
            self.add_interface(PivotPin(d=d), ia)
        self.d, self.grip, self.length = d, grip, L
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Clevis pin d{self.d:g} x {self.grip:g}",
            category="Pneumatics/Rod attachments",
        )
