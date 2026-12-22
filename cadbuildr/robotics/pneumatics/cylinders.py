"""Pneumatic cylinders: ISO 15552 profile, ISO 6432 round, ISO 21287 compact.

Frame of every cylinder assembly: +Z along the rod, the rear end face on
z = 0 (outward normal -Z), the rod advancing toward +Z. The piston rod is
its own part on a ``SliderJoint`` (foundation ``SlideRail`` /
``SlideCarriage``) whose offset is ``stroke_position`` (0 = retracted,
``stroke`` = extended, joint limits = the stroke), so the viewer animates
it. Exposed interfaces: ``front_mount`` / ``rear_mount``
(:class:`~.interfaces.CylinderMount`, the standard's thread pattern),
``rod_end`` (:class:`~.interfaces.PistonRodEnd`, KK thread),
``port_front`` / ``port_rear`` (:class:`~.interfaces.PortThread`).

Dimensions: :mod:`.tables` (Festo DSBG / DSNU / ADN catalogues for the ISO
interface dimensions; sources there).
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, Literal, Optional

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.interfaces import (
    Interface,
    PivotHole,
    SlideCarriage,
    SlideRail,
    mate_rule,
)
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._common import bom, check_position, check_stroke, int_key, pick, segment_area
from ._geom import COLOURS, PneumaticPart, anchor_at, hex_coords, named, rounded_rect
from .calc import BUCKLING_CASES, buckling_check, cylinder_force
from .interfaces import CylinderMount, PistonRodEnd, PortThread, RodEndSocket
from .tables import ADN, ISO15552, ROUND_SERIES
from .threads import thread_spec

__all__ = [
    "CompactCylinder",
    "CompactCylinderBody",
    "CylinderCap",
    "ISO15552Cylinder",
    "PistonRod",
    "ProfileBarrel",
    "RodNut",
    "RoundCylinder",
    "RoundCylinderBody",
]

_UP = (0.0, 1.0, 0.0)


class BarrelEnd(Interface):
    """End face of a cylinder barrel (+Z outward): an end cap seats on it."""

    PARAMS = ("standard", "size")
    ROLE = "female"
    CLOCK_SYMMETRY = 4


class CapSeat(Interface):
    """Inner face of a cylinder end cap (+Z toward the barrel)."""

    PARAMS = ("standard", "size")
    ROLE = "male"
    CLOCK_SYMMETRY = 4


mate_rule(CapSeat, BarrelEnd, equal=["standard", "size"])(None)


# --------------------------------------------------------------------------- #
# ISO 15552 geometry (cap length, piston) derived from the table
# --------------------------------------------------------------------------- #


def iso15552_layout(bore: int) -> Dict[str, float]:
    """Cap length, zero-stroke barrel length and piston width of an
    ISO 15552 cylinder.

    Estimated: the end-cap length is not in the standard; it is the larger
    of (port centre PL + half the EE major diameter + 2 mm wall) and (RT
    thread depth BG + 3 mm), so the port and the TG threads fit inside the
    cap; the barrel is what is left of L8. Piston width = 0.3 bore + 8 mm,
    capped by the zero-stroke barrel length.
    """
    d = ISO15552[bore]
    ee = thread_spec(d["EE"])
    cap = round(max(d["PL"] + ee.major / 2 + 2.0, d["BG"] + 3.0), 2)
    barrel0 = d["L8"] - 2 * cap
    piston = round(min(0.3 * bore + 8.0, barrel0 - 1.0), 2)
    return {"cap": cap, "barrel0": barrel0, "piston": piston}


_SLOT = dict(open=4.0, inner=6.2, lip=1.2, depth=5.0)  # Estimated C-slot


def _slot_pts(half: float, rot: int):
    """Sensor C-slot outline on the face at distance ``half`` (rotated by
    ``rot`` * 90 deg); the outline overshoots the face by 0.5 mm."""
    o, i, lip, dp = _SLOT["open"] / 2, _SLOT["inner"] / 2, _SLOT["lip"], _SLOT["depth"]
    pts = [(-o, half + 0.5), (-o, half - lip), (-i, half - lip), (-i, half - dp),
           (i, half - dp), (i, half - lip), (o, half - lip), (o, half + 0.5)]  # fmt: skip
    c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][rot]
    out = []
    for x, y in pts:
        out += [x * c - y * s, x * s + y * c]
    area = 2 * o * lip + 2 * i * (dp - lip)  # inside the material only
    return out, area


@part(
    category="Pneumatics/Cylinders/ISO 15552",
    name="ISO 15552 profile barrel",
    standard="ISO 15552",
    description="Square aluminium profile barrel with sensor C-slots on four faces and the end-cap screw channels on the TG pattern.",
    configurations={
        "Ø32 x 100": dict(bore=32, stroke=100),
        "Ø63 x 200": dict(bore=63, stroke=200),
    },
)
class ProfileBarrel(PneumaticPart):
    """ISO 15552 profile barrel (+Z along the bore, rear end on z = 0).

    ISO 15552 / Festo DSBG: bore, E, TG (sources in :mod:`.tables`).
    Estimated: the outer profile is the end-cap square E with a 0.06 E
    corner radius; sensor C-slots 4.0 mm opening, 6.2 mm inside, 5 mm deep
    (slot for T-slot proximity sensors); screw channels on the TG square
    at the RT tap-drill diameter; vendor profiles add inner chambers
    (Festo DSBC-50: 31 g barrel per 10 mm stroke against 50 g here).

    Args:
        bore: piston diameter.
        stroke: stroke; the barrel is the zero-stroke barrel + stroke.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(
        self, bore: OneOf[ISO15552] = 32, stroke: Num(min=1, max=2000, step=1) = 100
    ):
        bore = int_key(ISO15552, bore, "ISO 15552 bore")
        d = ISO15552[bore]
        self._init_tracking()
        lay = iso15552_layout(bore)
        stroke = check_stroke(stroke, 0, 2800, "ProfileBarrel")
        L = lay["barrel0"] + stroke
        E = d["E"]
        coords, bulges, area = rounded_rect(E, E, 0.06 * E)
        self.prism(coords, 0.0, L, bulges=bulges, area=area)
        self.disc(bore / 2, 0.0, L, cut=True)
        for rot in range(4):
            pts, a = _slot_pts(E / 2, rot)
            self.prism(pts, 0.0, L, area=a, cut=True)
        rt = thread_spec(d["RT"])
        g = d["TG"] / 2
        for sx in (-1, 1):
            for sy in (-1, 1):
                self.disc(rt.tap_drill / 2, 0.0, L, cx=sx * g, cy=sy * g, cut=True)
        self.bore, self.stroke, self.length, self.E = bore, stroke, L, E
        rear = anchor_at(self, "rear", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        front = anchor_at(self, "front", (0, 0, L), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
        self.add_interface(BarrelEnd(standard="ISO 15552", size=bore), rear)
        self.add_interface(BarrelEnd(standard="ISO 15552", size=bore), front)
        slide = anchor_at(self, "slide", (0, 0, 0), z_axis=(0, 0, 1), x_axis=_UP)
        self.add_interface(SlideRail(profile=f"ISO15552-{bore}"), slide)
        self.paint(COLOURS["anodised"])

    def __bom__(self):
        return bom(
            self,
            designation=f"ISO 15552 profile barrel Ø{self.bore} x {self.length:g}",
            procurement="make",
            category="Pneumatics/Cylinders",
        )


@part(
    category="Pneumatics/Cylinders/ISO 15552",
    name="ISO 15552 end cap",
    standard="ISO 15552",
    description="Front (bearing) or rear end cap: E square with TG-pattern RT mounting threads, EE port, front spigot B x VA and rod bore.",
    configurations={
        "Front Ø32": dict(bore=32, end="front"),
        "Rear Ø50": dict(bore=50, end="rear"),
    },
)
class CylinderCap(PneumaticPart):
    """ISO 15552 end cap. Frame: outer (mounting) face on z = 0, +Z out of
    it; the cap occupies z in [-cap, 0] (the spigot stands on z > 0).

    ISO 15552 (Festo DSBG datasheet): E, TG, RT, BG (min. thread depth),
    EE, PL, B (d11), VA, MM. Estimated: cap length (see
    :func:`iso15552_layout`), 0.06 E corner radius, rod bore MM + 1 mm.

    Args:
        bore: piston diameter.
        end: ``front`` (rod side: spigot, rod bore) or ``rear``.
    """

    MATERIAL: ClassVar[str] = "die-cast aluminium"

    def __init__(
        self, bore: OneOf[ISO15552] = 32, end: Literal["front", "rear"] = "front"
    ):
        bore = int_key(ISO15552, bore, "ISO 15552 bore")
        if end not in ("front", "rear"):
            raise ValueError(f"CylinderCap: end must be 'front' or 'rear', got {end!r}")
        d = ISO15552[bore]
        self._init_tracking()
        cap = iso15552_layout(bore)["cap"]
        E = d["E"]
        coords, bulges, area = rounded_rect(E, E, 0.06 * E)
        self.prism(coords, -cap, 0.0, bulges=bulges, area=area)
        if end == "front":
            self.disc(d["B"] / 2, 0.0, d["VA"])
            self.disc((d["MM"] + 1.0) / 2, -cap, d["VA"], cut=True)
        g = d["TG"] / 2
        for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
            a = anchor_at(
                self,
                f"thread_{i}",
                (sx * g, sy * g, 0),
                z_axis=(0, 0, 1),
                x_axis=(1, 0, 0),
            )
            self.threaded_port(a, d["RT"], depth=d["BG"])
        port = anchor_at(
            self, "port", (0, E / 2, -d["PL"]), z_axis=_UP, x_axis=(1, 0, 0)
        )
        spec = thread_spec(d["EE"])
        self.threaded_port(
            port, d["EE"], depth=min(spec.port_depth(), E / 2 - bore / 2 + 1.5)
        )
        self.add_interface(PortThread(thread=d["EE"], name=f"{end} port"), port)
        # anchor +X = -X of the cylinder: a mounting's -Y (foot base) lands on
        # the cylinder's -Y, opposite the ports, with clock 0 on both ends
        face = anchor_at(self, "mount", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(-1, 0, 0))
        self.add_interface(CylinderMount(standard="ISO 15552", size=bore), face)
        seat = anchor_at(
            self, "seat", (0, 0, -cap), z_axis=(0, 0, -1), x_axis=(1, 0, 0)
        )
        self.add_interface(CapSeat(standard="ISO 15552", size=bore), seat)
        self.bore, self.end, self.cap_length = bore, end, cap
        self.paint(COLOURS["aluminium"])

    def __bom__(self):
        return bom(
            self,
            designation=f"ISO 15552 {self.end} cap Ø{self.bore}",
            procurement="make",
            category="Pneumatics/Cylinders",
        )


@part(
    category="Pneumatics/Cylinders",
    name="Piston and rod",
    description="Piston with two seal grooves on a steel piston rod with wrench flats and a male KK rod thread.",
    configurations={
        "ISO 15552 Ø32": dict(rod=12, thread="M10x1.25", length=150, piston_d=32)
    },
)
class PistonRod(PneumaticPart):
    """Piston + rod. Frame: +Z along the rod, piston rear face on z = 0,
    rod end shoulder (``rod_end``) at z = ``length``; the KK thread
    continues ``thread_length`` beyond it.

    Estimated: piston width (given by the cylinder), two seal grooves 0.1
    piston width wide, 1 mm deep; rod-end chamfer.

    Args:
        rod: rod diameter MM.
        thread: rod thread KK.
        length: piston rear face to rod shoulder.
        piston_d: piston diameter (= bore; modelled 0.2 mm under).
        piston_width: piston width.
        thread_length: KK thread length (default 1.8 d).
        flats: wrench flats across (None: round rod).
        flats_length: length of the flats behind the shoulder.
        female_thread: model a female thread (depth = thread_length) in the
            rod end instead of a male one (ISO 21287 compact cylinders).
        modeled_threads: add the helical ISO thread to a male metric KK.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(
        self,
        rod: Num(min=3, max=40) = 12,
        thread: str = "M10x1.25",
        length: Num(min=10, max=3000) = 150,
        piston_d: Num(min=6, max=125) = 32,
        piston_width: Optional[float] = None,
        thread_length: Optional[float] = None,
        flats: Optional[float] = None,
        flats_length: float = 8.0,
        female_thread: bool = False,
        modeled_threads: bool = False,
    ):
        self._init_tracking()
        r = rod / 2
        wp = float(piston_width or round(0.3 * piston_d + 8, 2))
        if wp >= length:
            raise ValueError(f"PistonRod: piston width {wp:g} >= rod length {length:g}")
        rp = piston_d / 2 - 0.2
        gw, gd = 0.1 * wp, min(1.0, 0.1 * piston_d)
        z1, z2 = 0.15 * wp, 0.75 * wp
        profile = [(0, 0), (rp, 0), (rp, z1), (rp - gd, z1), (rp - gd, z1 + gw), (rp, z1 + gw),
                   (rp, z2), (rp - gd, z2), (rp - gd, z2 + gw), (rp, z2 + gw), (rp, wp), (0, wp)]  # fmt: skip
        self.lathe(profile)
        ch = min(0.5, 0.1 * rod)
        self.lathe([(0, wp), (r, wp), (r, length - ch), (r - ch, length), (0, length)])
        spec = thread_spec(thread)
        tl = float(thread_length or round(1.8 * spec.major, 1))
        if flats:
            h = flats / 2
            z_hi = length - 1.0 if not female_thread else length - 0.5
            z_lo = max(wp + 1.0, z_hi - flats_length)
            for sx in (-1, 1):
                x0, x1 = (h, r + 1) if sx > 0 else (-r - 1, -h)
                self.box(x0, x1, -r - 1, r + 1, z_lo, z_hi, cut=True, track=False)
            self._track(-2 * segment_area(r, h) * (z_hi - z_lo))
        end = anchor_at(
            self, "rod_end", (0, 0, length), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        if female_thread:
            self.threaded_port(end, thread, depth=tl)
        else:
            self.external_thread_z(
                thread, length, tl, anchor="rod_end", modeled=modeled_threads
            )
        self.add_interface(PistonRodEnd(thread=spec.designation), end)
        slide = anchor_at(self, "slide", (0, 0, 0), z_axis=(0, 0, 1), x_axis=_UP)
        self.add_interface(SlideCarriage(profile=None), slide)
        self.rod, self.thread, self.length, self.piston_width = (
            rod,
            spec.designation,
            length,
            wp,
        )
        self.thread_length, self.female_thread = tl, female_thread
        self.paint(COLOURS["chrome"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Piston rod Ø{self.rod:g} {self.thread}",
            procurement="make",
            category="Pneumatics/Cylinders",
        )


# DIN 439 thin hex nut heights (m) for the rod threads.
_DIN439_M = {
    "M4": 2.2,
    "M6": 3.2,
    "M8": 4,
    "M10": 5,
    "M12": 6,
    "M16": 8,
    "M20": 10,
    "M27": 13.5,
}


@part(
    category="Pneumatics/Cylinders",
    name="Piston rod lock nut",
    standard="DIN 439 / ISO 4035 (thin hex nut, fine thread)",
    description="Thin hex lock nut for the piston rod thread (A/F from the ISO 15552 cylinder datasheet).",
    configurations={
        "M10x1.25": dict(thread="M10x1.25"),
        "M16x1.5": dict(thread="M16x1.5"),
    },
)
class RodNut(PneumaticPart):
    """Rod lock nut. Frame: bearing face on z = 0 (+Z out of the other face).

    A/F: Festo DSBG datasheet (beta2: 17 / 19 / 24 / 30 / 41 for M10x1.25 /
    M12x1.25 / M16x1.5 / M20x1.5 / M27x2); height m: DIN 439 thin nut;
    30 degree chamfers on both faces.

    Args:
        thread: rod thread.
    """

    MATERIAL: ClassVar[str] = "galvanised steel"
    AF: ClassVar[dict] = {"M4": 7, "M6": 10, "M8": 13, "M10x1.25": 17, "M12x1.25": 19, "M16x1.5": 24,
          "M20x1.5": 30, "M27x2": 41, "M10": 17, "M12": 19, "M16": 24, "M20": 30}  # fmt: skip

    def __init__(
        self,
        thread: OneOf[
            ["M10x1.25", "M12x1.25", "M16x1.5", "M20x1.5", "M27x2", "M4", "M6", "M8"]
        ] = "M10x1.25",
    ):
        spec = thread_spec(thread)
        af = pick(self.AF, spec.designation, "rod nut thread")
        m = _DIN439_M[f"M{spec.major:g}"]
        self._init_tracking()
        coords, area = hex_coords(af)
        self.prism(coords, 0.0, m, area=area)
        # 30 degree chamfer on both faces: turn away the hex corners outside
        # the A/F circle with a lathe ring.
        R = af / math.sqrt(3)
        c = (R - af / 2) * math.tan(math.radians(30))
        for z0, z1 in ((0.0, c), (m, m - c)):
            self.lathe(
                [(af / 2, z0), (R + 0.01, z0), (R + 0.01, z1)], cut=True, track=False
            )  # hex corners only (not tracked)
        face = anchor_at(self, "face", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.threaded_port(
            anchor_at(self, "top", (0, 0, m), z_axis=(0, 0, 1)),
            spec.designation,
            depth=m,
        )
        self.add_interface(RodEndSocket(thread=spec.designation), face)
        self.thread, self.af, self.height = spec.designation, af, m
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Rod lock nut {self.thread} AF{self.af}",
            standard="DIN 439",
            category="Pneumatics/Accessories",
        )


def _attach(asm, part_, own, target, **kw):
    return asm.connect(part_.interface(own), target, **kw)


class _CylinderChecks:
    """``__checks__`` shared by the cylinder assemblies: Euler buckling of
    the extended rod under the push force (or ``load_n``)."""

    def __checks__(self):
        out = []
        F = float(self.load_n) if self.load_n is not None else self.forces["extend_n"]
        res = buckling_check(
            rod_d=self.rod_diameter,
            free_length=self.stroke + self.rod_extension,
            load_n=F,
            mounting=self.mounting,
            safety=self.buckling_safety,
        )
        self.buckling = res
        delta = {k: round(v, 1) for k, v in res.items() if isinstance(v, float)}
        if not res["ok"]:
            out.append(
                {
                    "severity": "error",
                    "code": "pneumatics.buckling",
                    "message": (
                        f"rod Ø{self.rod_diameter:g} buckles: {F:.0f} N push at {self.stroke:g} mm stroke "
                        f"({self.mounting}, K={res['K']:g}) > allowable {res['allowable_n']:.0f} N "
                        f"(Euler {res['euler_n']:.0f} N / safety {self.buckling_safety:g})"
                    ),
                    "delta": delta,
                    "fix": "shorten the stroke, pick a larger bore (thicker rod), guide the load or use a mounting with a smaller buckling factor",
                }
            )
        else:
            out.append(
                {
                    "severity": "info",
                    "code": "pneumatics.buckling",
                    "message": f"buckling OK: {F:.0f} N <= {res['allowable_n']:.0f} N allowable ({self.mounting})",
                    "delta": delta,
                }
            )
        return out


def _cyl_inputs(owner, stroke, stroke_position, pressure_bar, load_n, mounting, safety):
    if mounting not in BUCKLING_CASES:
        from .errors import unknown

        raise unknown("buckling mounting case", mounting, BUCKLING_CASES)
    owner.pressure_bar = float(pressure_bar)
    owner.load_n = None if load_n in (None, "", 0) else float(load_n)
    owner.mounting = mounting
    owner.buckling_safety = float(safety)


@assembly(
    category="Pneumatics/Cylinders/ISO 15552",
    name="ISO 15552 profile cylinder",
    standard="ISO 15552 (Festo DSBC / SMC CP96 compatible interface)",
    description="Double-acting profile cylinder, bores 32-125: profile barrel with sensor slots, two end caps with the TG mounting threads and EE ports, piston rod on a slider joint driven by stroke_position.",
    configurations={
        "Ø32 x 100": dict(bore=32, stroke=100),
        "Ø50 x 200": dict(bore=50, stroke=200),
        "Ø63 x 320 extended": dict(bore=63, stroke=320, stroke_position=320),
        "Ø125 x 500": dict(bore=125, stroke=500),
    },
    featured=True,
    example={"bore": 50, "stroke": 200, "stroke_position": 100},
)
class ISO15552Cylinder(_CylinderChecks, Assembly):
    """ISO 15552 double-acting profile cylinder (frame: see module doc).

    Body length L8 + stroke, rod end shoulder at WH (+ stroke_position)
    from the front cap face, KK thread A long beyond it (ISO 15552, Festo
    DSBG datasheet). ``forces`` holds F = p A on both sides at
    ``pressure_bar``; ``__checks__`` checks Euler buckling of the extended
    rod (see :func:`~.calc.buckling_check`).

    Args:
        bore: piston diameter (ISO 15552: 32, 40, 50, 63, 80, 100, 125).
        stroke: stroke, 1 .. 2800 mm.
        stroke_position: rod position, 0 (retracted) .. stroke; the slider joint's offset.
        pressure_bar: working pressure for ``forces`` and the buckling check.
        load_n: axial load to check for buckling (default: the push force at pressure_bar).
        mounting: buckling case (Euler length factor): fixed-free, pinned-pinned, fixed-pinned, fixed-guided, fixed-fixed.
        buckling_safety: safety factor on the Euler load.
        modeled_threads: model the helical KK rod thread (slow); default cosmetic.
    """

    def __init__(
        self,
        bore: OneOf[ISO15552] = 50,
        stroke: Num(min=1, max=2800, step=1) = 100,
        stroke_position: Num(min=0, max=2800, step=1) = 0,
        pressure_bar: Num(min=0, max=12, step=0.5, unit="bar") = 6,
        load_n: Optional[float] = None,
        mounting: OneOf[list(BUCKLING_CASES)] = "pinned-pinned",
        buckling_safety: Num(min=1, max=10, step=0.5) = 3.5,
        modeled_threads: bool = False,
    ):
        bore = int_key(ISO15552, bore, "ISO 15552 bore")
        d = ISO15552[bore]
        stroke = check_stroke(stroke, 1, 2800, "ISO15552Cylinder")
        pos = check_position(stroke_position, stroke, "ISO15552Cylinder")
        _cyl_inputs(self, stroke, pos, pressure_bar, load_n, mounting, buckling_safety)
        lay = iso15552_layout(bore)
        cap = lay["cap"]
        barrel = named(ProfileBarrel(bore=bore, stroke=stroke), "barrel")
        front = named(CylinderCap(bore=bore, end="front"), "front_cap")
        rear = named(CylinderCap(bore=bore, end="rear"), "rear_cap")
        body = d["L8"] + stroke
        rod_len = body + d["WH"] - cap
        rod = PistonRod(
            rod=d["MM"], thread=d["KK"], length=rod_len, piston_d=bore,
            piston_width=lay["piston"], thread_length=d["A"], flats=d["SW"],
            flats_length=min(0.6 * d["WH"], d["WH"] - d["VA"] - 2), modeled_threads=modeled_threads,
        )  # fmt: skip
        named(rod, "piston_rod")
        self.ground(barrel, at=(0.0, 0.0, cap))
        self.connect(front.interface("seat"), barrel.interface("front"))
        self.connect(
            rear.interface("seat"), barrel.interface("rear"), clock=2
        )  # port on top too
        self.rod_joint = self.connect(
            rod.interface("slide"),
            barrel.interface("slide"),
            offset=pos,
            limits=(0.0, stroke),
        )
        self.expose(front.interface("mount"), as_="front_mount")
        self.expose(rear.interface("mount"), as_="rear_mount")
        self.expose(front.interface("port"), as_="port_front")
        self.expose(rear.interface("port"), as_="port_rear")
        self.expose(rod.interface("rod_end"), as_="rod_end")
        self.barrel, self.front_cap, self.rear_cap, self.piston_rod = (
            barrel,
            front,
            rear,
            rod,
        )
        self.bore, self.stroke, self.stroke_position = bore, stroke, pos
        self.rod_diameter, self.rod_thread = float(d["MM"]), d["KK"]
        self.body_length = body
        self.rod_extension = float(d["WH"])
        self.forces = cylinder_force(bore, d["MM"], self.pressure_bar)
        self.port_thread = d["EE"]

    def __bom__(self):
        return {
            "designation": f"ISO 15552 cylinder Ø{self.bore} x {self.stroke:g}",
            "standard": "ISO 15552",
            "explode": True,
            "part_number": getattr(self, "part_number", None),
        }


# --------------------------------------------------------------------------- #
# ISO 6432 round cylinders
# --------------------------------------------------------------------------- #


def _round_dims(series: str, bore: Any):
    table = pick(ROUND_SERIES, series, "round cylinder series")
    bore = int_key(table, bore, f"{series} bore")
    return bore, table[bore]


def iso6432_layout(bore: int, series: str = "ISO 6432") -> Dict[str, float]:
    """Cap lengths and zero-stroke barrel of an ISO 6432 cylinder.

    Estimated: each end cap is 2 PL long (the EE port centred on it); the
    barrel tube is L2 - BF - 2 caps; piston width 0.6 x barrel."""
    d = _round_dims(series, bore)[1]
    cap = 2 * d["PL"]
    barrel0 = d["L2"] - d["BF"] - 2 * cap
    return {"cap": cap, "barrel0": barrel0, "piston": round(0.6 * barrel0, 2)}


@part(
    category="Pneumatics/Cylinders/ISO 6432",
    name="ISO 6432 round cylinder body",
    standard="ISO 6432",
    description="Round mini-cylinder body: barrel tube, rear cap with clevis eye, front cap with the BE nose thread, two EE ports.",
    configurations={
        "Ø16 x 50": dict(bore=16, stroke=50),
        "Ø25 x 100": dict(bore=25, stroke=100),
    },
)
class RoundCylinderBody(PneumaticPart):
    """ISO 6432 body (one part: crimped tube + caps). Frame: rear cap face on
    z = 0, nose face at z = L2 + stroke.

    ISO 6432 / Festo DSNU-8..25 datasheet: D4 barrel OD, D end-cap
    diameter, BE x BF nose thread, B nose spigot, CD / EW rear eye, EE, PL,
    L2. Estimated: cap lengths (:func:`iso6432_layout`); the rear eye is a
    lug EW thick, pin centre XC - ZJ behind the rear face, rounded with the
    radius that ends L behind the face; 0.3 mm tube wall clearance.

    Args:
        bore: piston diameter (8, 10, 12, 16, 20, 25).
        stroke: stroke.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(
        self,
        bore: OneOf[[6, 8, 10, 12, 16, 20, 25]] = 16,
        stroke: Num(min=1, max=500, step=1) = 50,
        series: Literal["ISO 6432", "SMC CJ2"] = "ISO 6432",
    ):
        bore, d = _round_dims(series, bore)
        stroke = check_stroke(stroke, 1, 500, "RoundCylinderBody")
        self._init_tracking()
        lay = iso6432_layout(bore, series)
        cap, b0 = lay["cap"], lay["barrel0"]
        z_tube1 = cap + b0 + stroke
        z_front = z_tube1 + cap
        z_nose = z_front + d["BF"]
        R, Rt, r = d["D"] / 2, d["D4"] / 2, bore / 2
        # Tube, caps (with the bore inside the tube) and the nose spigot.
        self.lathe([(r, cap), (Rt, cap), (Rt, z_tube1), (r, z_tube1)])
        self.lathe([(0, 0), (R, 0), (R, cap), (0, cap)])
        self.lathe(
            [
                (d["MM"] / 2 + 0.5, z_tube1),
                (R, z_tube1),
                (R, z_front),
                (d["MM"] / 2 + 0.5, z_front),
            ]
        )
        self.external_thread_z(
            d["BE"], z_front, d["BF"], anchor="nose", r_inner=d["MM"] / 2 + 0.5
        )
        if d.get("CD"):
            # Rear clevis eye: lug EW thick (along x), pin axis along x.
            zc = -(d["XC"] - d["ZJ"])
            er = d["L"] + zc  # radius about the pin reaching L behind the face
            er = max(er, d["CD"] / 2 + 1.5)
            h = d["EW"] / 2
            plane = self.yz()  # sketch u = part Y, v = part Z; extruded along X
            self.box(-er, er, zc, 0.0, -h, h, plane=plane)
            self.disc(er, -h, h, cx=0.0, cy=zc, plane=plane, track=False)
            self._track(math.pi * er * er / 2 * 2 * h)  # the half disc outside the box
            self.disc(d["CD"] / 2, -h, h, cx=0.0, cy=zc, plane=plane, cut=True)
        # Ports on the caps (+Y).
        for name, z in (("port_rear", cap / 2), ("port_front", z_tube1 + cap / 2)):
            a = anchor_at(self, name, (0, R, z), z_axis=_UP, x_axis=(1, 0, 0))
            self.threaded_port(
                a, d["EE"], depth=min(thread_spec(d["EE"]).port_depth(), R - r)
            )
            self.add_interface(PortThread(thread=d["EE"], name=name), a)
        nose = anchor_at(
            self, "nose_mount", (0, 0, z_front), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        self.add_interface(CylinderMount(standard=series, size=bore), nose)
        if d.get("CD"):
            eye = anchor_at(
                self, "rear_eye", (h, 0, zc), z_axis=(1, 0, 0), x_axis=(0, 0, -1)
            )
            self.add_interface(PivotHole(d=d["CD"]), eye)
        slide = anchor_at(self, "slide", (0, 0, cap), z_axis=(0, 0, 1), x_axis=_UP)
        self.add_interface(SlideRail(profile=f"ISO6432-{bore}"), slide)
        self.bore, self.stroke, self.nose_z, self.series = bore, stroke, z_nose, series
        self.front_z = z_front
        self.paint(COLOURS["aluminium"])

    def __bom__(self):
        return bom(
            self,
            designation=f"ISO 6432 cylinder body Ø{self.bore} x {self.stroke:g}",
            procurement="make",
            category="Pneumatics/Cylinders",
        )


@part(
    category="Pneumatics/Cylinders/ISO 6432",
    name="ISO 6432 mounting nut",
    standard="ISO 6432",
    description="Hex mounting nut for the ISO 6432 nose thread (KV across flats, KW thick).",
    configurations={"Ø16": dict(bore=16), "Ø25": dict(bore=25)},
)
class NoseNut(PneumaticPart):
    """Nose mounting nut. Frame: bearing face on z = 0, +Z out of it (away
    from the cylinder when fitted).

    Festo DSNU datasheet: KV (A/F), KW (height), BE (thread).

    Args:
        bore: cylinder bore the nut belongs to.
    """

    MATERIAL: ClassVar[str] = "galvanised steel"

    def __init__(
        self,
        bore: OneOf[[6, 8, 10, 12, 16, 20, 25]] = 16,
        series: Literal["ISO 6432", "SMC CJ2"] = "ISO 6432",
    ):
        bore, d = _round_dims(series, bore)
        self._init_tracking()
        coords, area = hex_coords(d["KV"])
        self.prism(coords, 0.0, d["KW"], area=area)
        top = anchor_at(self, "top", (0, 0, d["KW"]), z_axis=(0, 0, 1))
        self.threaded_port(top, d["BE"], depth=d["KW"])
        face = anchor_at(self, "face", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(MountingFace(standard=series, size=bore), face)
        self.bore, self.thread = bore, d["BE"]
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"ISO 6432 mounting nut {self.thread}",
            category="Pneumatics/Accessories",
        )


@assembly(
    category="Pneumatics/Cylinders/ISO 6432",
    name="ISO 6432 round cylinder",
    standard="ISO 6432 (Festo DSNU / SMC C85 compatible interface)",
    description="Double-acting round mini cylinder, bores 8-25: body with nose thread and rear eye, mounting nut, piston rod with KK thread on a slider joint.",
    configurations={
        "Ø16 x 50": dict(bore=16, stroke=50),
        "Ø25 x 100 extended": dict(bore=25, stroke=100, stroke_position=100),
        "Ø10 x 25": dict(bore=10, stroke=25),
    },
    example={"bore": 16, "stroke": 50, "stroke_position": 25},
)
class RoundCylinder(_CylinderChecks, Assembly):
    """ISO 6432 double-acting round cylinder (frame: module doc; the rod end
    shoulder sits WF + stroke_position in front of the nose face).

    Args:
        bore: piston diameter (8, 10, 12, 16, 20, 25).
        stroke: stroke, 1 .. 500 mm.
        stroke_position: rod position 0 .. stroke.
        pressure_bar: working pressure for ``forces``.
        load_n: axial load for the buckling check (default the push force).
        mounting: buckling case.
        buckling_safety: safety factor on the Euler load.
        with_nut: fit the nose mounting nut.
    """

    def __init__(
        self,
        bore: OneOf[[6, 8, 10, 12, 16, 20, 25]] = 16,
        stroke: Num(min=1, max=500, step=1) = 50,
        stroke_position: Num(min=0, max=500, step=1) = 0,
        pressure_bar: Num(min=0, max=10, step=0.5, unit="bar") = 6,
        load_n: Optional[float] = None,
        mounting: OneOf[list(BUCKLING_CASES)] = "pinned-pinned",
        buckling_safety: Num(min=1, max=10, step=0.5) = 3.5,
        with_nut: bool = True,
        series: Literal["ISO 6432", "SMC CJ2"] = "ISO 6432",
    ):
        bore, d = _round_dims(series, bore)
        stroke = check_stroke(stroke, 1, 500, "RoundCylinder")
        pos = check_position(stroke_position, stroke, "RoundCylinder")
        _cyl_inputs(self, stroke, pos, pressure_bar, load_n, mounting, buckling_safety)
        lay = iso6432_layout(bore, series)
        body = named(RoundCylinderBody(bore=bore, stroke=stroke, series=series), "body")
        rod_len = body.nose_z + d["WF"] - lay["cap"]
        rod = PistonRod(
            rod=d["MM"], thread=d["KK"], length=rod_len, piston_d=bore,
            piston_width=lay["piston"], thread_length=d["AM"], flats=d["SW"],
            flats_length=min(0.5 * d["WF"], 6.0),
        )  # fmt: skip
        named(rod, "piston_rod")
        self.ground(body)
        self.rod_joint = self.connect(
            rod.interface("slide"),
            body.interface("slide"),
            offset=pos,
            limits=(0.0, stroke),
        )
        if with_nut:
            self.nut = named(NoseNut(bore=bore, series=series), "mounting_nut")
            self.connect(self.nut.interface("face"), body.interface("nose_mount"))
        self.expose(body.interface("nose_mount"), as_="front_mount")
        if d.get("CD"):
            self.expose(body.interface("rear_eye"), as_="rear_eye")
        self.expose(body.interface("port_front"), as_="port_front")
        self.expose(body.interface("port_rear"), as_="port_rear")
        self.expose(rod.interface("rod_end"), as_="rod_end")
        self.body, self.piston_rod = body, rod
        self.bore, self.stroke, self.stroke_position, self.series = (
            bore,
            stroke,
            pos,
            series,
        )
        self.rod_diameter, self.rod_thread = float(d["MM"]), d["KK"]
        self.rod_extension = float(d["WF"])
        self.forces = cylinder_force(bore, d["MM"], self.pressure_bar)
        self.port_thread = d["EE"]

    def __bom__(self):
        return {
            "designation": f"{self.series} cylinder Ø{self.bore} x {self.stroke:g}",
            "standard": self.series,
            "explode": True,
            "part_number": getattr(self, "part_number", None),
        }


# --------------------------------------------------------------------------- #
# ISO 21287 compact cylinders
# --------------------------------------------------------------------------- #


@part(
    category="Pneumatics/Cylinders/ISO 21287",
    name="ISO 21287 compact cylinder body",
    standard="ISO 21287",
    description="Compact cylinder body: E square block with the four TG mounting bores tapped RT from both ends and two EE ports on the top face.",
    configurations={
        "Ø32 x 25": dict(bore=32, stroke=25),
        "Ø50 x 40": dict(bore=50, stroke=40),
    },
)
class CompactCylinderBody(PneumaticPart):
    """ISO 21287 body. Frame: rear face on z = 0, front face at z = ZA + stroke.

    ISO 21287 / Festo ADN datasheet: E, ZA, TG, RT, BG, EE, PL, MM.
    The four TG holes are drilled through at the RT tap drill and threaded
    BG deep from both faces (``thread_*`` anchors, threaded ``ScrewHole``
    interfaces), so the cylinder is screwed on from either end or bolted
    through. Estimated: 0.08 E corner radius; one-piece body (the real body
    is a profile with two caps); rear cap thickness 0.25 ZA.

    Args:
        bore: piston diameter (20, 25, 32, 40, 50, 63, 80, 100).
        stroke: stroke.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(self, bore: OneOf[ADN] = 32, stroke: Num(min=1, max=500, step=1) = 25):
        from cadbuildr.foundation.interfaces import ScrewHole

        bore = int_key(ADN, bore, "ISO 21287 bore")
        d = ADN[bore]
        stroke = check_stroke(stroke, 1, 500, "CompactCylinderBody")
        self._init_tracking()
        L = d["ZA"] + stroke
        E = d["E"]
        rear = round(0.25 * d["ZA"], 2)
        coords, bulges, area = rounded_rect(E, E, 0.08 * E)
        self.prism(coords, 0.0, L, bulges=bulges, area=area)
        self.disc(bore / 2, rear, L - 0.5 * rear, cut=True)
        self.disc(d["MM"] / 2 + 0.5, L - 0.5 * rear, L, cut=True)
        rt = thread_spec(d["RT"])
        g = d["TG"] / 2
        i = 0
        for sx, sy in [(1, 1), (-1, 1), (-1, -1), (1, -1)]:
            self.disc(rt.tap_drill / 2, 0.0, L, cx=sx * g, cy=sy * g, cut=True)
            for face, z, nz in (("front", L, 1), ("rear", 0.0, -1)):
                a = anchor_at(
                    self,
                    f"thread_{face}_{i}",
                    (sx * g, sy * g, z),
                    z_axis=(0, 0, nz),
                    x_axis=(1, 0, 0),
                )
                depth = min(d["BG"], L / 2)
                self.countersink(a, rt.major / 2, rt.tap_drill / 2)
                self.record_thread(a.name.value, rt, "internal", depth)
                self.add_interface(
                    ScrewHole(size=d["RT"], depth=depth, thread=True),
                    a,
                    group=f"{face}_threads",
                )
            i += 1
        for name, z in (("port_rear", d["PL"]), ("port_front", L - d["PL"])):
            a = anchor_at(self, name, (0, E / 2, z), z_axis=_UP, x_axis=(1, 0, 0))
            self.threaded_port(
                a,
                d["EE"],
                depth=min(thread_spec(d["EE"]).port_depth(), E / 2 - bore / 2),
            )
            self.add_interface(PortThread(thread=d["EE"], name=name), a)
        for face, z, nz in (("front_mount", L, 1), ("rear_mount", 0.0, -1)):
            a = anchor_at(self, face, (0, 0, z), z_axis=(0, 0, nz), x_axis=(-nz, 0, 0))
            self.add_interface(CylinderMount(standard="ISO 21287", size=bore), a)
        slide = anchor_at(self, "slide", (0, 0, rear), z_axis=(0, 0, 1), x_axis=_UP)
        self.add_interface(SlideRail(profile=f"ISO21287-{bore}"), slide)
        self.bore, self.stroke, self.length, self.rear_wall = bore, stroke, L, rear
        self.paint(COLOURS["anodised"])

    def __bom__(self):
        return bom(
            self,
            designation=f"ISO 21287 compact body Ø{self.bore} x {self.stroke:g}",
            procurement="make",
            category="Pneumatics/Cylinders",
        )


@assembly(
    category="Pneumatics/Cylinders/ISO 21287",
    name="ISO 21287 compact cylinder",
    standard="ISO 21287 (Festo ADN / SMC C55 compatible interface)",
    description="Double-acting compact (short-stroke) cylinder: square body with through mounting holes tapped both ends, female (or male) rod thread, rod on a slider joint.",
    configurations={
        "Ø32 x 25": dict(bore=32, stroke=25),
        "Ø50 x 40 male rod": dict(bore=50, stroke=40, rod_end="male"),
        "Ø80 x 50": dict(bore=80, stroke=50),
    },
    example={"bore": 32, "stroke": 25, "stroke_position": 10},
)
class CompactCylinder(_CylinderChecks, Assembly):
    """ISO 21287 compact cylinder; rod end WH + stroke_position in front of
    the body. Rod end: ``female`` KF thread AF deep (basic version) or
    ``male`` KK thread A long (Festo ADN variant A).

    Args:
        bore: piston diameter.
        stroke: stroke, 1 .. 500 mm.
        stroke_position: rod position 0 .. stroke.
        rod_end: female (basic) or male rod thread.
        pressure_bar: working pressure for ``forces``.
        load_n: axial load for the buckling check.
        mounting: buckling case.
        buckling_safety: safety factor on the Euler load.
    """

    def __init__(
        self,
        bore: OneOf[ADN] = 32,
        stroke: Num(min=1, max=500, step=1) = 25,
        stroke_position: Num(min=0, max=500, step=1) = 0,
        rod_end: Literal["female", "male"] = "female",
        pressure_bar: Num(min=0, max=10, step=0.5, unit="bar") = 6,
        load_n: Optional[float] = None,
        mounting: OneOf[list(BUCKLING_CASES)] = "fixed-free",
        buckling_safety: Num(min=1, max=10, step=0.5) = 3.5,
    ):
        bore = int_key(ADN, bore, "ISO 21287 bore")
        d = ADN[bore]
        if rod_end not in ("female", "male"):
            raise ValueError(
                f"CompactCylinder: rod_end must be 'female' or 'male', got {rod_end!r}"
            )
        stroke = check_stroke(stroke, 1, 500, "CompactCylinder")
        pos = check_position(stroke_position, stroke, "CompactCylinder")
        _cyl_inputs(self, stroke, pos, pressure_bar, load_n, mounting, buckling_safety)
        body = named(CompactCylinderBody(bore=bore, stroke=stroke), "body")
        piston = round(min(0.3 * bore + 6, 0.5 * d["ZA"]), 2)
        rod_len = body.length + d["WH"] - body.rear_wall
        female = rod_end == "female"
        rod = PistonRod(
            rod=d["MM"], thread=d["KF"] if female else d["KK"], length=rod_len, piston_d=bore,
            piston_width=piston, thread_length=d["AF"] if female else d["A"], female_thread=female,
        )  # fmt: skip
        named(rod, "piston_rod")
        self.ground(body)
        self.rod_joint = self.connect(
            rod.interface("slide"),
            body.interface("slide"),
            offset=pos,
            limits=(0.0, stroke),
        )
        for name in ("front_mount", "rear_mount", "port_front", "port_rear"):
            self.expose(body.interface(name), as_=name)
        self.expose(rod.interface("rod_end"), as_="rod_end")
        self.body, self.piston_rod = body, rod
        self.bore, self.stroke, self.stroke_position, self.rod_end = (
            bore,
            stroke,
            pos,
            rod_end,
        )
        self.rod_diameter = float(d["MM"])
        self.rod_thread = rod.thread
        self.rod_extension = float(d["WH"])
        self.forces = cylinder_force(bore, d["MM"], self.pressure_bar)
        self.port_thread = d["EE"]

    def __bom__(self):
        return {
            "designation": f"ISO 21287 compact cylinder Ø{self.bore} x {self.stroke:g}",
            "standard": "ISO 21287",
            "explode": True,
            "part_number": getattr(self, "part_number", None),
        }


from .interfaces import MountingFace  # noqa: E402  (used by NoseNut)
