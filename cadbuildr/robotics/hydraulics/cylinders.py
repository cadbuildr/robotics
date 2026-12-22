"""Hydraulic cylinders: ISO 6020-2 compact tie-rod (160 bar) and an ISO 6022
mill-type (250 bar) envelope.

Frame of every cylinder: +Z along the rod, the cap's rear face on z = 0,
the rod advancing toward +Z. The piston rod is its own part on a slider
joint (foundation ``SlideRail`` / ``SlideCarriage``) whose offset is
``stroke_position`` (0 = retracted, ``stroke`` = extended; joint limits =
the stroke), so viewers animate it.

ISO 6020-2 layout (Tables 1-5, see :mod:`.tables`): rod shoulder at
``ZJ + stroke`` from the cap rear face (retracted), head front face
``WF`` behind it, ports EE (ISO 1179-1 BSPP, narrow spot face) at ``Y``
behind the shoulder and ``PJ + stroke`` apart. Mountings:

* ``MP1``: fixed clevis on the cap, slot CB, pin CD at L behind the cap,
  radius MR (pin to shoulder XC + stroke);
* ``MP3``: fixed eye on the cap, width EW, same CD / L / MR;
* ``ME5``: rectangular head flange UO x E, F thick, four FB holes TO x R;
* ``MS2``: side lugs under head and cap (holes SB on TS, overall US).

``forces`` holds push / pull at ``pressure_bar``; ``__checks__`` checks the
pressure against the series rating (160 bar ISO 6020-2, 250 bar ISO 6022)
and piston-rod buckling at full extension (:func:`~.calc.buckling_check`).
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, Optional

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.checks import issue
from cadbuildr.foundation.interfaces import PivotHole, SlideCarriage, SlideRail
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._geom import (
    COLOURS,
    HydraulicPart,
    bom,
    chamfered_square,
    hex_coords,
    named,
    rect_coords,
)
from .calc import BUCKLING_CASES, buckling_check, cylinder_force
from .errors import StrokeError, unknown
from .interfaces import CylinderMount, PistonRodEnd
from .ports import cut_port, port_spec
from .tables import (
    ESTIMATED_6020,
    ESTIMATED_6022,
    ISO6020_PRESSURE_BAR,
    ISO6022_PRESSURE_BAR,
    ISO_6020_2,
    ISO_6020_MS2,
    ISO_6022,
    ROD_THREADS,
)
from .threads import thread_spec

__all__ = [
    "ISO6020Cylinder",
    "ISO6022BodyEnvelope",
    "ISO6022CylinderEnvelope",
    "ME5Flange",
    "MOUNTINGS",
    "PistonRod",
    "TieRod",
    "TieRodNut",
    "CylinderBarrel",
    "CylinderCap",
    "CylinderHead",
    "iso6020_layout",
]

MOUNTINGS = ("MP1", "MP3", "ME5", "MS2")
_UP = (0.0, 1.0, 0.0)
_ISO4032 = {5: (8, 4.7), 6: (10, 5.2), 8: (13, 6.8), 12: (18, 10.8), 16: (24, 14.8),
            22: (32, 18.0), 27: (41, 23.8), 30: (46, 25.6)}  # fmt: skip
# MP1 clevis lug thickness (Estimated: half the slot, at least 6 mm).
_LUG = lambda cb: max(0.5 * cb, 6.0)  # noqa: E731


def _bore(bore: Any) -> int:
    for k in ISO_6020_2:
        if str(k) == str(bore).strip():
            return k
    raise unknown("ISO 6020-2 bore", bore, ISO_6020_2)


def _rod(bore: int, rod: Any) -> int:
    rods = ISO_6020_2[bore]["rods"]
    if rod is None:
        return rods[0]
    for r in rods:
        if str(r) == str(rod).strip():
            return r
    raise unknown(f"ISO 6020-2 rod for bore {bore}", rod, rods)


def _stroke(stroke: Any, owner: str, hi: float = 3000.0) -> float:
    try:
        s = float(stroke)
    except (TypeError, ValueError):
        raise StrokeError(
            f"{owner}: stroke must be a number of mm, got {stroke!r}"
        ) from None
    if not (0.0 <= s <= hi) or not math.isfinite(s):
        raise StrokeError(f"{owner}: stroke {s:g} mm outside 0 .. {hi:g} mm")
    return s


def iso6020_layout(
    bore: Any, stroke: float = 0.0, mounting: str = "MP1"
) -> Dict[str, float]:
    """Axial layout (mm, cap rear face z = 0) of an ISO 6020-2 cylinder."""
    b = _bore(bore)
    d = ISO_6020_2[b]
    s = float(stroke)
    shoulder = d["ZJ"] + s
    z_front = shoulder - d["WF"]  # mounting face (flange front for ME5)
    flange = d["F"] if mounting == "ME5" else 0.0
    z_head = z_front - flange
    head_len = 2.0 * (d["Y"] - d["WF"])
    z_cap_port = d["ZJ"] - d["Y"] - d["PJ"]
    cap_len = 2.0 * z_cap_port
    tie_r = thread_spec(d["tie_rod"]).major / 2
    wall = min(0.12 * b + 3.0, d["TG"] * math.sqrt(2) / 2 - tie_r - 0.5 - b / 2)
    tube0 = (d["ZJ"] - d["WF"] - flange - head_len) - cap_len
    return {
        "shoulder": shoulder, "z_front": z_front, "z_head": z_head, "head_len": head_len,
        "head_port": z_head - head_len / 2, "cap_len": cap_len, "cap_port": z_cap_port,
        "tube_od": b + 2 * wall, "wall": wall, "spigot": 4.0, "tube0": tube0,
        "piston": round(min(0.45 * b + 5.0, tube0 - 1.0), 2), "flange": flange,
    }  # fmt: skip


# --------------------------------------------------------------------------- #
# Parts
# --------------------------------------------------------------------------- #


class _EndBlock(HydraulicPart):
    """Shared head / cap block: chamfered E square, tie-rod holes, EE port,
    tube spigot recess."""

    MATERIAL: ClassVar[str] = "steel"

    def _block(self, bore, z0, z1, recess_at, port_z, tapped: bool):
        d = ISO_6020_2[bore]
        lay = self.layout
        E = d["E"]
        coords, area = chamfered_square(E, 0.08 * E)
        self.prism(coords, z0, z1, area=area)
        # tube spigot recess (the barrel seats in it)
        z_r = z1 - lay["spigot"] if recess_at == "top" else z0
        self.disc(lay["tube_od"] / 2, z_r, z_r + lay["spigot"], cut=True)
        tr = thread_spec(d["tie_rod"])
        g = d["TG"] / 2
        for sx in (-1, 1):
            for sy in (-1, 1):
                if tapped:  # tie rods screw into the cap
                    depth = min(1.5 * tr.major, z1 - z0 - 3.0)
                    self.disc(
                        tr.minor_internal / 2,
                        z1 - depth,
                        z1,
                        cx=sx * g,
                        cy=sy * g,
                        cut=True,
                    )
                else:
                    self.disc(
                        tr.major / 2 + 0.5, z0, z1, cx=sx * g, cy=sy * g, cut=True
                    )
        if tapped:
            self.record_thread(
                "tie_rods", tr, "internal", min(1.5 * tr.major, z1 - z0 - 3.0)
            )
        spec = port_spec("BSPP", d["EE"], narrow=True)
        cut_port(self, "port", (0.0, E / 2, port_z), _UP, "BSPP", d["EE"], x=(0, 0, 1), narrow=True,
                 pressure_bar=ISO6020_PRESSURE_BAR)  # fmt: skip
        return spec


@part(
    category="Hydraulics/Cylinders/ISO 6020-2",
    name="ISO 6020-2 cylinder cap",
    standard="ISO 6020-2",
    description="Cap end block: chamfered E square, tapped tie-rod holes (MP1/MP3) or clearance holes, ISO 1179 EE port and passage, tube spigot recess, integral MP1 clevis / MP3 eye or MS2 lugs.",
    configurations={
        "Ø50 MP1": dict(bore=50, mounting="MP1"),
        "Ø63 MP3": dict(bore=63, mounting="MP3"),
        "Ø40 MS2": dict(bore=40, mounting="MS2"),
    },
)
class CylinderCap(_EndBlock):
    """ISO 6020-2 cap (cylinder frame: rear face z = 0).

    Sources: ISO 6020-2 Tables 1-5 (E, EE, ZJ, Y, PJ; MP1 CB / CD / MR / L;
    MP3 EW). Estimated: see ``tables.ESTIMATED_6020`` (cap length 2 x the
    cap-port distance, TG, MS2 lugs, clevis lug thickness 0.5 CB).

    Args:
        bore: 25 .. 200.
        mounting: MP1, MP3, ME5 or MS2.
    """

    def __init__(
        self,
        bore: OneOf[list(ISO_6020_2)] = 50,
        mounting: OneOf[list(MOUNTINGS)] = "MP1",
    ):
        self._init_tracking()
        b = _bore(bore)
        if mounting not in MOUNTINGS:
            raise unknown("ISO 6020-2 mounting", mounting, MOUNTINGS)
        d = ISO_6020_2[b]
        self.layout = lay = iso6020_layout(b, 0.0, mounting)
        tapped = mounting in ("MP1", "MP3")
        self._block(b, 0.0, lay["cap_len"], "top", lay["cap_port"], tapped)
        # passage from the cap's inner face to the port
        rp = port_spec("BSPP", d["EE"], narrow=True).passage_d / 2
        self.disc(
            rp, lay["cap_port"], lay["cap_len"] - lay["spigot"], cut=True, track=False
        )
        if mounting == "MP1":
            self._clevis(d, single=False)
        elif mounting == "MP3":
            self._clevis(d, single=True)
        elif mounting == "MS2":
            _lugs(self, b, 0.0, lay["cap_len"])
        self.bore, self.mounting = b, mounting
        self.estimated = [
            ESTIMATED_6020,
            "volume approximate: port / passage cuts overlap",
        ]
        self.paint(COLOURS["paint_blue"])

    def _clevis(self, d, single: bool) -> None:
        MR, L, CD = d["MR"], d["L"], d["CD"]
        if single:
            spans = [(-d["EW"] / 2, d["EW"] / 2)]
        else:
            t = _LUG(d["CB"])
            spans = [(-d["CB"] / 2 - t, -d["CB"] / 2), (d["CB"] / 2, d["CB"] / 2 + t)]
        b = 1.0  # tan(180 deg / 4): semicircle
        coords = [-MR, 0.0, -MR, -L, MR, -L, MR, 0.0]
        area = 2 * MR * L + math.pi * MR * MR / 2
        for x0, x1 in spans:
            self.prism(coords, 0.0, x1 - x0, pos=(x0, 0, 0), axis=(1, 0, 0), x_axis=(0, 1, 0),
                       bulges=[0.0, b, 0.0, 0.0], area=area)  # fmt: skip
            self.disc(
                CD / 2,
                0.0,
                x1 - x0,
                pos=(x0, 0.0, -L),
                axis=(1, 0, 0),
                x_axis=(0, 1, 0),
                cut=True,
            )
        pin = self.anchor_at("pin", (spans[-1][1], 0.0, -L), (1, 0, 0), (0, 1, 0))
        self.add_interface(PivotHole(d=float(CD)), pin)
        self.clevis_spans = spans

    def __bom__(self):
        return bom(self, designation=f"ISO 6020-2 cap Ø{self.bore} {self.mounting}", procurement="make",
                   category="Hydraulics/Cylinders")  # fmt: skip


def _lugs(part_: HydraulicPart, bore: int, z0: float, z1: float) -> None:
    """MS2 side lugs on both sides of the block bottom (foot plane y = -E/2)."""
    d, m = ISO_6020_2[bore], ISO_6020_MS2[bore]
    E = d["E"]
    for sx in (-1, 1):
        xa, xb = sorted((sx * E / 2, sx * m["US"] / 2))
        part_.box(xa, xb, -E / 2, -E / 2 + m["ST"], z0, z1)
        part_.disc(m["SB"] / 2, 0.0, m["ST"], pos=(sx * m["TS"] / 2, -E / 2, (z0 + z1) / 2),
                   axis=(0, 1, 0), x_axis=(1, 0, 0), cut=True)  # fmt: skip


@part(
    category="Hydraulics/Cylinders/ISO 6020-2",
    name="ISO 6020-2 cylinder head",
    standard="ISO 6020-2",
    description="Head end block: chamfered E square, rod gland bore, tie-rod clearance holes, ISO 1179 EE port, tube spigot recess; MS2 lugs.",
    configurations={"Ø50": dict(bore=50), "Ø100 MS2": dict(bore=100, mounting="MS2")},
)
class CylinderHead(_EndBlock):
    """ISO 6020-2 head (cylinder frame, stroke 0).

    Estimated: head length 2 (Y - WF) with the EE port in its middle; rod
    bore MM + 1 mm (the gland seals / wiper are not modelled).

    Args:
        bore: 25 .. 200.
        rod: rod diameter (ISO 6020-2 Table 1 rods for the bore).
        mounting: MP1, MP3, ME5 or MS2.
        stroke: stroke (sets the head's axial position).
    """

    def __init__(self, bore: OneOf[list(ISO_6020_2)] = 50, rod: Optional[int] = None,
                 mounting: OneOf[list(MOUNTINGS)] = "MP1", stroke: Num(min=0, max=3000) = 0):  # fmt: skip
        self._init_tracking()
        b = _bore(bore)
        r = _rod(b, rod)
        self.layout = lay = iso6020_layout(b, stroke, mounting)
        z1 = lay["z_head"]
        z0 = z1 - lay["head_len"]
        self._block(b, z0, z1, "bottom", lay["head_port"], tapped=False)
        self.disc(r / 2 + 0.5, z0 + lay["spigot"], z1, cut=True)
        rp = port_spec("BSPP", ISO_6020_2[b]["EE"], narrow=True).passage_d / 2
        self.disc(rp, z0 + lay["spigot"], lay["head_port"], cut=True, track=False)
        if mounting == "MS2":
            _lugs(self, b, z0, z1)
        self.bore, self.rod, self.mounting, self.z0, self.z1 = b, r, mounting, z0, z1
        self.estimated = [
            ESTIMATED_6020,
            "volume approximate: port / passage cuts overlap",
        ]
        self.paint(COLOURS["paint_blue"])

    def __bom__(self):
        return bom(self, designation=f"ISO 6020-2 head Ø{self.bore}/{self.rod}", procurement="make",
                   category="Hydraulics/Cylinders")  # fmt: skip


@part(
    category="Hydraulics/Cylinders/ISO 6020-2",
    name="ME5 head flange",
    standard="ISO 6020-2 ME5",
    description="Rectangular head flange UO x E, thickness F, four FB holes on TO x R, tie-rod and rod clearance holes.",
    configurations={"Ø50": dict(bore=50), "Ø100": dict(bore=100)},
)
class ME5Flange(HydraulicPart):
    """ME5 flange (frame: front mounting face z = 0, +Z out of it; the
    flange occupies z = -F .. 0).

    ISO 6020-2:1991 Table 2: TO, FB (ISO 273 medium holes), R, UO, F (max).

    Args:
        bore: 25 .. 200.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, bore: OneOf[list(ISO_6020_2)] = 50):
        self._init_tracking()
        b = _bore(bore)
        d = ISO_6020_2[b]
        F, E = d["F"], d["E"]
        coords, area = rect_coords(d["UO"], E)
        self.prism(coords, -F, 0.0, area=area)
        for sx in (-1, 1):
            for sy in (-1, 1):
                self.disc(
                    d["FB"] / 2,
                    -F,
                    0.0,
                    cx=sx * d["TO"] / 2,
                    cy=sy * d["R"] / 2,
                    cut=True,
                )
                tr = thread_spec(d["tie_rod"])
                self.disc(
                    tr.major / 2 + 0.5,
                    -F,
                    0.0,
                    cx=sx * d["TG"] / 2,
                    cy=sy * d["TG"] / 2,
                    cut=True,
                )
        self.disc(max(d["rods"]) / 2 + 1.0, -F, 0.0, cut=True)
        self.add_interface(
            CylinderMount(style="ME5", bore=b),
            self.anchor_at("mount", (0, 0, 0), (0, 0, 1), (1, 0, 0)),
        )
        self.bore, self.thickness = b, F
        self.paint(COLOURS["paint_blue"])

    def __bom__(self):
        return bom(self, designation=f"ISO 6020-2 ME5 flange Ø{self.bore}", procurement="make",
                   category="Hydraulics/Cylinders")  # fmt: skip


@part(
    category="Hydraulics/Cylinders/ISO 6020-2",
    name="Cylinder barrel",
    standard="ISO 6020-2 (honed tube, EN 10305-1 E355 class)",
    description="Honed cylinder tube: bore = the cylinder bore, length = the zero-stroke tube + stroke + both spigots; carries the piston-rod slide rail.",
    configurations={
        "Ø50 x 200": dict(bore=50, stroke=200),
        "Ø100 x 500": dict(bore=100, stroke=500),
    },
)
class CylinderBarrel(HydraulicPart):
    """Cylinder tube (cylinder frame). ``slide`` (:class:`SlideRail`) sits
    on the axis at z = 0 for the rod.

    Estimated: wall 0.12 bore + 3 mm (capped so the tie rods clear it).

    Args:
        bore: 25 .. 200.
        stroke: stroke.
        mounting: MP1, MP3, ME5 or MS2 (head position).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, bore: OneOf[list(ISO_6020_2)] = 50, stroke: Num(min=0, max=3000) = 100,
                 mounting: OneOf[list(MOUNTINGS)] = "MP1"):  # fmt: skip
        self._init_tracking()
        b = _bore(bore)
        s = _stroke(stroke, "CylinderBarrel")
        lay = iso6020_layout(b, s, mounting)
        z0 = lay["cap_len"] - lay["spigot"]
        z1 = lay["z_head"] - lay["head_len"] + lay["spigot"]
        self.tube(lay["tube_od"] / 2, b / 2, z0, z1)
        self.add_interface(
            SlideRail(profile=f"ISO6020-2-{b}"),
            self.anchor_at("slide", (0, 0, 0), (0, 0, 1), _UP),
        )
        self.bore, self.stroke, self.length, self.od = b, s, z1 - z0, lay["tube_od"]
        self.estimated = [ESTIMATED_6020]
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(self, designation=f"Honed tube Ø{self.bore} x {self.length:g}", procurement="make",
                   category="Hydraulics/Cylinders")  # fmt: skip


@part(
    category="Hydraulics/Cylinders/ISO 6020-2",
    name="Tie rod",
    standard="ISO 6020-2 (MX tie-rod pattern TG)",
    description="Tie rod with cosmetic threads at both ends.",
    configurations={"M12x1.25 x 250": dict(thread="M12x1.25", length=250)},
)
class TieRod(HydraulicPart):
    """Tie rod (frame: rod along +Z from z = 0). Threads ``2 d`` long at both
    ends (cosmetic, ISO 261).

    Args:
        thread: tie-rod thread.
        length: overall length.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, thread: str = "M12x1.25", length: Num(min=20, max=4000) = 250):
        self._init_tracking()
        spec = thread_spec(thread)
        L = float(length)
        tl = min(2 * spec.major, 0.3 * L)
        self.tube(spec.major / 2, 0.0, tl, L - tl)
        self.external_thread(spec, tl, tl, anchor="end_a", direction=-1)
        self.external_thread(spec, L - tl, tl, anchor="end_b")
        self.thread, self.length = spec.designation, L
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(self, designation=f"Tie rod {self.thread} x {self.length:g}", procurement="make",
                   category="Hydraulics/Cylinders")  # fmt: skip


@part(
    category="Hydraulics/Cylinders/ISO 6020-2",
    name="Tie-rod nut",
    standard="ISO 4032 (A/F, height) / ISO 8675 fine threads",
    description="Hex nut on a tie rod: ISO 4032 A/F and height, cosmetic internal thread, 30 deg chamfers.",
    configurations={
        "M12x1.25": dict(thread="M12x1.25"),
        "M5x0.8": dict(thread="M5x0.8"),
    },
)
class TieRodNut(HydraulicPart):
    """Hex nut (frame: bearing face z = 0, +Z out of the other face).

    Args:
        thread: thread (M5 .. M30, coarse or fine).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, thread: str = "M12x1.25"):
        self._init_tracking()
        spec = thread_spec(thread)
        key = int(round(spec.major))
        if key not in _ISO4032:
            raise unknown("ISO 4032 nut size", thread, [f"M{k}" for k in _ISO4032])
        af, m = _ISO4032[key]
        coords, area = hex_coords(af)
        self.prism(coords, 0.0, m, area=area)
        self.revolve(
            [
                (0, 0),
                (spec.minor_internal / 2, 0),
                (spec.minor_internal / 2, m),
                (0, m),
            ],
            cut=True,
        )
        R = af / math.sqrt(3)
        c = (R - af / 2) * math.tan(math.radians(30))
        for z0, z1 in ((0.0, c), (m, m - c)):
            self.revolve(
                [(af / 2, z0), (R + 0.01, z0), (R + 0.01, z1)], cut=True, track=False
            )
        self.record_thread("face", spec, "internal", m)
        self.thread, self.af, self.height = spec.designation, af, m
        self.paint(COLOURS["black"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Hex nut ISO 4032 {self.thread}",
            category="Hydraulics/Cylinders",
        )


@part(
    category="Hydraulics/Cylinders",
    name="Piston rod with piston",
    standard="ISO 6020-2 / ISO 6022 (rod MM, rod thread KK x A)",
    description="Chromed piston rod with its piston and the male KK rod thread (cosmetic), on a slide carriage.",
    configurations={"Ø28 M20x1.5": dict(rod=28, bore=50, length=250)},
)
class PistonRod(HydraulicPart):
    """Piston rod (cylinder frame at offset 0): piston ``piston_width`` wide
    from ``z_piston``, rod to the shoulder at ``z_shoulder``, KK thread A
    long beyond it. ``rod_end`` (:class:`~.interfaces.PistonRodEnd`) on the
    shoulder; ``slide`` (:class:`SlideCarriage`) on the axis at z = 0.

    Estimated: piston width (see :func:`iso6020_layout`), piston OD = bore
    - 0.2 mm (seals not modelled).

    Args:
        rod: rod diameter.
        bore: piston (bore) diameter.
        length: piston rear face to rod shoulder.
        thread: rod thread KK (default per rod, ISO 6020-2 Table 1).
        thread_length: thread length A.
        z_piston: piston rear face in the cylinder frame.
        piston_width: piston width.
    """

    MATERIAL: ClassVar[str] = "chrome steel"

    def __init__(self, rod: int = 28, bore: float = 50, length: Num(min=10, max=4000) = 250,
                 thread: Optional[str] = None, thread_length: Optional[float] = None,
                 z_piston: float = 0.0, piston_width: float = 20.0):  # fmt: skip
        self._init_tracking()
        kk, a = ROD_THREADS.get(int(rod), (None, None))
        thread = thread or kk
        if thread is None:
            raise unknown("rod diameter (KK thread)", rod, ROD_THREADS)
        spec = thread_spec(thread)
        A = float(thread_length if thread_length is not None else a or 1.5 * spec.major)
        z0, wp = float(z_piston), float(piston_width)
        zs = z0 + float(length)
        self.tube(bore / 2 - 0.1, 0.0, z0, z0 + wp)
        self.tube(rod / 2, 0.0, z0 + wp, zs)
        if spec.major > rod:
            raise ValueError(f"rod thread {thread} larger than rod Ø{rod}")
        self.external_thread(spec, zs, A, anchor="rod_end")
        self.add_interface(
            PistonRodEnd(thread=spec.designation),
            self.anchor_at("rod_end", (0, 0, zs), (0, 0, 1), (1, 0, 0)),
        )
        self.add_interface(
            SlideCarriage(profile=None),
            self.anchor_at("slide", (0, 0, 0), (0, 0, 1), _UP),
        )
        self.rod, self.thread, self.thread_length, self.z_shoulder = (
            int(rod),
            spec.designation,
            A,
            zs,
        )
        self.paint(COLOURS["chrome"])

    def __bom__(self):
        return bom(self, designation=f"Piston rod Ø{self.rod} {self.thread}", procurement="make",
                   category="Hydraulics/Cylinders")  # fmt: skip


# --------------------------------------------------------------------------- #
# Assemblies
# --------------------------------------------------------------------------- #


class _CylinderChecks:
    """Pressure-series and buckling ``__checks__`` shared by the cylinders."""

    SERIES_BAR: ClassVar[float] = ISO6020_PRESSURE_BAR
    SERIES: ClassVar[str] = "ISO 6020-2"

    def __checks__(self):
        out = []
        if self.pressure_bar > self.SERIES_BAR + 1e-9:
            out.append(issue("error", "hydraulics.cylinder_pressure",
                             f"{self.pressure_bar:g} bar > {self.SERIES} nominal {self.SERIES_BAR:g} bar",
                             delta={"pressure_bar": self.pressure_bar, "rating_bar": self.SERIES_BAR},
                             fix="use an ISO 6022 (250 bar) cylinder or lower the pressure"))  # fmt: skip
        F = float(self.load_n) if self.load_n is not None else self.forces["push_n"]
        res = buckling_check(
            self.rod_diameter,
            self.buckling_length,
            F,
            self.buckling_case,
            self.buckling_safety,
        )
        self.buckling = res
        delta = {
            k: v
            for k, v in res.items()
            if isinstance(v, (int, float)) and not isinstance(v, bool)
        }
        if not res["ok"]:
            out.append(issue("error", "hydraulics.buckling",
                             f"rod Ø{self.rod_diameter:g} buckles: {F:.0f} N > allowable {res['allowable_n']:.0f} N "
                             f"({res['method']}, {self.buckling_case}, L_k {res['L_k_mm']:.0f} mm, S={self.buckling_safety:g})",
                             delta=delta,
                             fix="pick a larger rod, shorten the stroke, guide the rod end or pivot-mount the cylinder"))  # fmt: skip
        else:
            out.append(issue("info", "hydraulics.buckling",
                             f"buckling OK: {F:.0f} N <= {res['allowable_n']:.0f} N ({res['method']}, {self.buckling_case})",
                             delta=delta))  # fmt: skip
        return out


_GUIDE_CASE = {
    ("pivot", "pivot"): "pinned-pinned",
    ("fixed", "free"): "fixed-free",
    ("fixed", "pivot"): "fixed-pinned",
    ("fixed", "guided"): "fixed-fixed",
    (
        "pivot",
        "free",
    ): "fixed-free",  # an unguided rod on a pivot behaves worse; treat as case 1
    ("pivot", "guided"): "pinned-pinned",
}


@assembly(
    category="Hydraulics/Cylinders/ISO 6020-2",
    name="ISO 6020-2 tie-rod cylinder",
    standard="ISO 6020-2 (160 bar compact series)",
    description="Double-acting tie-rod cylinder, bores 25-200: cap, head, honed barrel, four tie rods (+ nuts), piston rod on a slider joint, ISO 1179 EE ports; mountings MP1, MP3, ME5, MS2; force and buckling checks.",
    configurations={
        "Ø25/12 x 100 MP1": dict(bore=25, stroke=100, mounting="MP1"),
        "Ø50/28 x 200 MP3": dict(bore=50, rod=28, stroke=200, mounting="MP3"),
        "Ø63/36 x 300 ME5": dict(bore=63, rod=36, stroke=300, mounting="ME5"),
        "Ø100/56 x 400 MS2": dict(bore=100, rod=56, stroke=400, mounting="MS2"),
        "Ø200/140 x 500 MP1": dict(bore=200, rod=140, stroke=500, mounting="MP1"),
        "Ø40/18 x 800 ME5 (buckles)": dict(bore=40, rod=18, stroke=800, mounting="ME5"),
    },
    featured=True,
    example={
        "bore": 50,
        "rod": 28,
        "stroke": 200,
        "mounting": "MP1",
        "stroke_position": 100,
    },
)
class ISO6020Cylinder(_CylinderChecks, Assembly):
    """ISO 6020-2 cylinder (frame: module doc). Exposes ``rod_end``
    (:class:`~.interfaces.PistonRodEnd`), ``port_cap`` / ``port_head``
    (:class:`~.interfaces.HydraulicPort`, BSPP EE), and the mounting:
    ``pin`` (PivotHole, MP1 / MP3) or ``mount`` (CylinderMount, ME5 / MS2).

    Args:
        bore: 25, 32, 40, 50, 63, 80, 100, 125, 160, 200.
        rod: piston rod diameter (ISO 6020-2 Table 1 rods for the bore).
        stroke: stroke, 0 .. 3000 mm.
        stroke_position: rod position 0 (retracted) .. stroke (slider joint offset).
        mounting: MP1 (cap clevis), MP3 (cap eye), ME5 (head flange), MS2 (side lugs).
        pressure_bar: working pressure for forces and checks.
        load_n: axial rod load for the buckling check (default: push force).
        rod_end: rod-end support for buckling: pivot, free or guided.
        buckling_safety: safety factor on the buckling load.
    """

    def __init__(
        self,
        bore: OneOf[list(ISO_6020_2)] = 50,
        rod: Optional[int] = None,
        stroke: Num(min=0, max=3000, step=1) = 200,
        stroke_position: Num(min=0, max=3000, step=1) = 0,
        mounting: OneOf[list(MOUNTINGS)] = "MP1",
        pressure_bar: Num(min=0, max=400, step=5, unit="bar") = 160,
        load_n: Optional[float] = None,
        rod_end: OneOf[["pivot", "free", "guided"]] = "pivot",
        buckling_safety: Num(min=1, max=10, step=0.5) = 3.5,
    ):
        b = _bore(bore)
        r = _rod(b, rod)
        if mounting not in MOUNTINGS:
            raise unknown("ISO 6020-2 mounting", mounting, MOUNTINGS)
        s = _stroke(stroke, "ISO6020Cylinder")
        pos = float(stroke_position)
        if not (-1e-9 <= pos <= s + 1e-9):
            raise StrokeError(
                f"ISO6020Cylinder: stroke_position {pos:g} outside 0 .. {s:g} mm"
            )
        d = ISO_6020_2[b]
        lay = iso6020_layout(b, s, mounting)
        cap = named(CylinderCap(b, mounting), "cap")
        head = named(CylinderHead(b, r, mounting, s), "head")
        barrel = named(CylinderBarrel(b, s, mounting), "barrel")
        kk, A = ROD_THREADS[r]
        rod_part = named(
            PistonRod(
                r,
                b,
                lay["shoulder"] - lay["cap_len"],
                kk,
                A,
                lay["cap_len"],
                lay["piston"],
            ),
            "piston_rod",
        )
        self.ground(cap)
        self.ground(head)
        self.ground(barrel)
        self.rod_joint = self.connect(
            rod_part.interface("slide"),
            barrel.interface("slide"),
            offset=pos,
            limits=(0.0, s),
        )
        # tie rods (+ nuts) on the TG square
        tr = thread_spec(d["tie_rod"])
        nut_h = _ISO4032[int(round(tr.major))][1]
        tapped = mounting in ("MP1", "MP3")
        z_lo = (
            lay["cap_len"] - min(1.5 * tr.major, lay["cap_len"] - 3.0)
            if tapped
            else -nut_h - 2 * tr.pitch
        )
        z_hi = lay["z_front"] + nut_h + 2 * tr.pitch
        g = d["TG"] / 2
        self.tie_rods, self.nuts = [], []
        k = 0
        for sx in (-1, 1):
            for sy in (-1, 1):
                k += 1
                t = named(TieRod(tr.designation, z_hi - z_lo), f"tie_rod_{k}")
                self.ground(t, at=(sx * g, sy * g, z_lo))
                self.tie_rods.append(t)
                n = named(TieRodNut(tr.designation), f"nut_front_{k}")
                self.ground(n, at=(sx * g, sy * g, lay["z_front"]))
                self.nuts.append(n)
                if not tapped:
                    n2 = named(TieRodNut(tr.designation), f"nut_rear_{k}")
                    self.ground(n2, at=(sx * g, sy * g, -nut_h))
                    self.nuts.append(n2)
        self.expose(rod_part.interface("rod_end"), as_="rod_end")
        self.expose(cap.interface("port"), as_="port_cap")
        self.expose(head.interface("port"), as_="port_head")
        if mounting in ("MP1", "MP3"):
            self.expose(cap.interface("pin"), as_="pin")
            self.buckling_length = d["ZJ"] + d["L"] + 2 * s + A
            support = "pivot"
        elif mounting == "ME5":
            fl = named(ME5Flange(b), "flange")
            self.ground(fl, at=(0.0, 0.0, lay["z_front"]))
            self.expose(fl.interface("mount"), as_="mount")
            self.flange = fl
            self.buckling_length = d["WF"] + s + A
            support = "fixed"
        else:
            m = cap.anchor_at(
                "mount", (0.0, -d["E"] / 2, lay["cap_len"] / 2), (0, -1, 0), (1, 0, 0)
            )
            cap.add_interface(CylinderMount(style="MS2", bore=b), m)
            self.expose(cap.interface("mount"), as_="mount")
            self.buckling_length = d["ZJ"] + 2 * s + A - lay["cap_len"] / 2
            support = "fixed"
        self.buckling_case = _GUIDE_CASE[(support, rod_end)]
        self.cap, self.head, self.barrel, self.piston_rod = cap, head, barrel, rod_part
        self.bore, self.rod_diameter, self.stroke, self.stroke_position = (
            b,
            float(r),
            s,
            pos,
        )
        self.mounting, self.rod_thread, self.port_thread = mounting, kk, f"G{d['EE']}"
        self.pressure_bar = float(pressure_bar)
        self.load_n = None if load_n in (None, "", 0) else float(load_n)
        self.buckling_safety = float(buckling_safety)
        self.forces = cylinder_force(b, r, self.pressure_bar)
        self.layout = lay
        self.retracted_length = lay["shoulder"]

    def __bom__(self):
        return {"designation": f"ISO 6020-2 cylinder Ø{self.bore}/{self.rod_diameter:g} x {self.stroke:g} {self.mounting}",
                "standard": "ISO 6020-2", "explode": True}  # fmt: skip


# --------------------------------------------------------------------------- #
# ISO 6022 envelope
# --------------------------------------------------------------------------- #


def _bore6022(bore: Any) -> int:
    for k in ISO_6022:
        if str(k) == str(bore).strip():
            return k
    raise unknown("ISO 6022 bore", bore, ISO_6022)


_PORT6022 = {50: "M22x1.5", 63: "M27x2", 80: "M27x2", 100: "M33x2", 125: "M33x2", 140: "M42x2",
             160: "M42x2", 180: "M48x2", 200: "M48x2", 250: "M60x2", 320: "M60x2"}  # fmt: skip


@part(
    category="Hydraulics/Cylinders/ISO 6022",
    name="ISO 6022 cylinder body envelope",
    standard="ISO 6022 (250 bar mill type)",
    description="Keep-out of an ISO 6022 mill-type cylinder body: round body, MF3 head flange, real ISO 6149 ports and an MP5 rear eye with its pin bore; ZJ / WF / VE from ISO 6022 Table 1.",
    configurations={
        "Ø100 x 300": dict(bore=100, stroke=300),
        "Ø200 x 600": dict(bore=200, stroke=600),
    },
)
class ISO6022BodyEnvelope(HydraulicPart):
    """ISO 6022 body envelope (cylinder frame). Estimated: see
    ``tables.ESTIMATED_6022``. The eye pin axis is at z = -L (L = 0.8 x pin).

    Args:
        bore: 50 .. 320.
        stroke: stroke.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(
        self, bore: OneOf[list(ISO_6022)] = 100, stroke: Num(min=0, max=4000) = 300
    ):
        self._init_tracking()
        b = _bore6022(bore)
        d = ISO_6022[b]
        s = _stroke(stroke, "ISO6022BodyEnvelope", 4000)
        shoulder = d["ZJ"] + s
        z_front = shoulder - d["WF"]
        R = 0.725 * b + 15
        Rf = 0.95 * b + 20
        tf = 0.25 * b + 15
        self.tube(R, 0.0, 0.0, z_front - tf)
        self.tube(Rf, 0.0, z_front - tf, z_front)
        # rod bore through the head end
        rod = max(d["rods"])
        self.disc(rod / 2 + 0.5, z_front - tf - 0.2 * b, z_front, cut=True)
        # MP5 eye
        pin = round(0.5 * b, 0)
        Lp = 0.8 * pin + 0.6 * pin
        w = 0.7 * pin
        coords = [-pin, 0.0, -pin, -Lp, pin, -Lp, pin, 0.0]
        self.prism(coords, 0.0, w, pos=(-w / 2, 0, 0), axis=(1, 0, 0), x_axis=(0, 1, 0),
                   bulges=[0.0, 1.0, 0.0, 0.0], area=2 * pin * Lp + math.pi * pin * pin / 2)  # fmt: skip
        self.disc(
            pin / 2,
            0.0,
            w,
            pos=(-w / 2, 0.0, -Lp),
            axis=(1, 0, 0),
            x_axis=(0, 1, 0),
            cut=True,
        )
        self.add_interface(
            PivotHole(d=float(pin)),
            self.anchor_at("pin", (w / 2, 0.0, -Lp), (1, 0, 0), (0, 1, 0)),
        )
        port = _PORT6022[b]
        cut_port(
            self,
            "port_cap",
            (0.0, R, 0.6 * b),
            _UP,
            "ISO6149",
            port,
            x=(0, 0, 1),
            pressure_bar=ISO6022_PRESSURE_BAR,
        )
        cut_port(self, "port_head", (0.0, R, z_front - tf - 0.5 * b), _UP, "ISO6149", port, x=(0, 0, 1),
                 pressure_bar=ISO6022_PRESSURE_BAR)  # fmt: skip
        self.add_interface(
            SlideRail(profile=f"ISO6022-{b}"),
            self.anchor_at("slide", (0, 0, 0), (0, 0, 1), _UP),
        )
        self.bore, self.stroke, self.shoulder, self.z_front, self.pin_d, self.pin_z = (
            b,
            s,
            shoulder,
            z_front,
            pin,
            -Lp,
        )
        self.estimated = [ESTIMATED_6022]
        self.paint(COLOURS["envelope"])

    def __bom__(self):
        return bom(self, designation=f"ISO 6022 cylinder body envelope Ø{self.bore} x {self.stroke:g}",
                   category="Hydraulics/Cylinders")  # fmt: skip


@assembly(
    category="Hydraulics/Cylinders/ISO 6022",
    name="ISO 6022 mill-type cylinder (envelope)",
    standard="ISO 6022 (250 bar)",
    description="ISO 6022 mill-type cylinder as an envelope body with real ISO 6149 ports and an MP5 eye, plus the real piston rod (MM, KK x A) on a slider joint; force and buckling checks.",
    configurations={
        "Ø100/70 x 300": dict(bore=100, rod=70, stroke=300),
        "Ø200/140 x 800": dict(bore=200, rod=140, stroke=800),
    },
)
class ISO6022CylinderEnvelope(_CylinderChecks, Assembly):
    """ISO 6022 cylinder (frame: module doc); rod shoulder at ZJ + stroke.

    Args:
        bore: 50 .. 320.
        rod: rod diameter (ISO 6022 Table 1 rods for the bore).
        stroke: stroke.
        stroke_position: 0 .. stroke.
        pressure_bar: working pressure.
        load_n: axial rod load for buckling (default: push force).
        buckling_safety: safety factor on the buckling load.
    """

    SERIES_BAR: ClassVar[float] = ISO6022_PRESSURE_BAR
    SERIES: ClassVar[str] = "ISO 6022"

    def __init__(
        self,
        bore: OneOf[list(ISO_6022)] = 100,
        rod: Optional[int] = None,
        stroke: Num(min=0, max=4000, step=1) = 300,
        stroke_position: Num(min=0, max=4000, step=1) = 0,
        pressure_bar: Num(min=0, max=400, step=5, unit="bar") = 250,
        load_n: Optional[float] = None,
        buckling_safety: Num(min=1, max=10, step=0.5) = 3.5,
    ):
        b = _bore6022(bore)
        d = ISO_6022[b]
        rods = d["rods"]
        r = (
            rods[0]
            if rod is None
            else next((x for x in rods if str(x) == str(rod)), None)
        )
        if r is None:
            raise unknown(f"ISO 6022 rod for bore {b}", rod, rods)
        s = _stroke(stroke, "ISO6022CylinderEnvelope", 4000)
        pos = float(stroke_position)
        if not (-1e-9 <= pos <= s + 1e-9):
            raise StrokeError(
                f"ISO6022CylinderEnvelope: stroke_position {pos:g} outside 0 .. {s:g} mm"
            )
        body = named(ISO6022BodyEnvelope(b, s), "body_envelope")
        self.ground(body)
        z_p = 0.12 * b + 10.0
        wp = 0.4 * b
        rod_part = named(
            PistonRod(r, b, body.shoulder - z_p, d["KK"], d["A"], z_p, wp), "piston_rod"
        )
        self.rod_joint = self.connect(
            rod_part.interface("slide"),
            body.interface("slide"),
            offset=pos,
            limits=(0.0, s),
        )
        self.expose(rod_part.interface("rod_end"), as_="rod_end")
        self.expose(body.interface("port_cap"), as_="port_cap")
        self.expose(body.interface("port_head"), as_="port_head")
        self.expose(body.interface("pin"), as_="pin")
        self.body, self.piston_rod = body, rod_part
        self.bore, self.rod_diameter, self.stroke, self.stroke_position = (
            b,
            float(r),
            s,
            pos,
        )
        self.pressure_bar = float(pressure_bar)
        self.load_n = None if load_n in (None, "", 0) else float(load_n)
        self.buckling_safety = float(buckling_safety)
        self.buckling_case = "pinned-pinned"
        self.buckling_length = body.shoulder - body.pin_z + s + d["A"]
        self.forces = cylinder_force(b, r, self.pressure_bar)

    def __bom__(self):
        return {"designation": f"ISO 6022 cylinder Ø{self.bore}/{self.rod_diameter:g} x {self.stroke:g} (envelope)",
                "standard": "ISO 6022", "explode": True}  # fmt: skip
