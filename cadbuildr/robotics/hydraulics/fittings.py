"""Tube fittings: ISO 8434-1 24 degree cone (DIN 2353), ISO 8434-3 / SAE
J1453 O-ring face seal (ORFS), SAE J514 37 degree flare (JIC).

Every connector is a :class:`TubeFittingBody` (straight, stud / GE,
elbow, tee or bulkhead) whose ends carry the system's real male end:

* ``24DEG``: male metric nut thread (cosmetic) and the internal **24 degree
  cone** (12 degree half angle) from the cone mouth down to the tube bore,
  the tube bore to the **tube stop**, then the flow bore;
* ``ORFS``: male UN thread, a pilot and the **flat seal face** with its
  O-ring groove (face-seal gland from ``cadbuildr.stdlib.standards.seals``);
* ``JIC``: male UN thread and the **37 degree flare nose**.

Stud ends (``stud=`` ``ISO6149`` / ``ORB`` / ``BSPP`` / ``NPTF``) carry the
stud thread, the O-ring undercut (ISO 6149-2 / SAE J1926-2) and a
:class:`~.interfaces.StudEnd` that only fits a matching
:class:`~.interfaces.HydraulicPort`.

:class:`TubeNut`, :class:`CuttingRing` (24 degree), :class:`ORFSSleeve`
and :class:`JICSleeve` complete a connection; :class:`TubeFitting` is the
made-up assembly (body + nut + ring / sleeve + O-rings on every tube end),
placed only with ``connect``.

Frames: body centre on the origin; end ``a`` along +Z, ``b`` along -Z
(straight / bulkhead) or +X (elbow, tee), ``c`` along -X (tee), the stud
along -Z. Nut and sleeve frames: origin on the sealing plane, +Z away from
the body. Dimensions: :mod:`.tables` (ISO 8434-1 Table 1, ORFS / JIC
thread tables); what is estimated is listed in each docstring.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, ClassVar, Dict, List, Optional, Sequence, Tuple

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.library import OneOf
from cadbuildr.robotics._library import assembly, part

from cadbuildr.stdlib.standards.seals import gland

from ._geom import (
    COLOURS,
    HydraulicPart,
    bom,
    hex_coords,
    named,
    rect_coords,
    steinmetz_quarter,
)
from .errors import unknown
from .interfaces import (
    FittingEnd,
    SealElement,
    SealSeat,
    StudEnd,
    TubeSocket,
)
from .ports import ORing, oring_dims, port_spec
from .tables import (
    ESTIMATED_24,
    ESTIMATED_ORFS_JIC,
    ESTIMATED_STUD_RATINGS,
    ISO_8434_1,
    JIC,
    NUT24_AF,
    ORFS,
    TUBE_STOP24,
)
from .threads import thread_spec

__all__ = [
    "BulkheadLockNut",
    "CuttingRing",
    "EndDims",
    "JICSleeve",
    "ORFSSleeve",
    "SHAPES",
    "SYSTEMS",
    "TubeFitting",
    "TubeFittingBody",
    "TubeNut",
    "end_dims",
    "fitting_sizes",
    "stud_for",
]

SYSTEMS = ("24DEG", "ORFS", "JIC")
SHAPES = ("straight", "stud", "elbow", "tee", "bulkhead")
TAN12 = math.tan(math.radians(12))
TAN37 = math.tan(math.radians(37))

# Default stud thread per 24 degree size for BSPP / ORB / NPTF studs
# (catalogue pairing; ISO 6149 studs come from ISO 8434-1 Table 1).
_BSPP_FOR = {
    "L6": "1/8", "L8": "1/4", "L10": "1/4", "L12": "3/8", "L15": "1/2", "L18": "1/2",
    "L22": "3/4", "L28": "1", "L35": "1-1/4", "L42": "1-1/2", "S6": "1/4", "S8": "1/4",
    "S10": "3/8", "S12": "3/8", "S16": "1/2", "S20": "3/4", "S25": "1", "S30": "1-1/4",
    "S38": "1-1/2",
}  # fmt: skip
_ORB_FOR_OD = [(6.5, 4), (8.5, 5), (10.5, 6), (13.0, 8), (16.5, 10), (19.5, 12),
               (22.5, 14), (26.0, 16), (32.5, 20), (39.0, 24), (51.0, 32)]  # fmt: skip
_NPTF_FOR_OD = [
    (7, "1/8"),
    (11, "1/4"),
    (13, "3/8"),
    (16, "1/2"),
    (23, "3/4"),
    (51, "1"),
]


def _norm_system(system: str) -> str:
    key = str(system).upper().replace(" ", "").replace("°", "").replace("-", "")
    alias = {"24": "24DEG", "24DEGREE": "24DEG", "DIN2353": "24DEG", "ISO84341": "24DEG",
             "EO": "24DEG", "ISO84343": "ORFS", "J1453": "ORFS", "SAEJ1453": "ORFS",
             "J514": "JIC", "37": "JIC", "37DEG": "JIC", "SAEJ514": "JIC"}  # fmt: skip
    key = alias.get(key, key)
    if key not in SYSTEMS:
        raise unknown("tube-fitting system", system, SYSTEMS)
    return key


def _norm_size(system: str, size: Any):
    if system == "24DEG":
        key = str(size).upper().replace(" ", "")
        if key not in ISO_8434_1:
            raise unknown("ISO 8434-1 size", size, ISO_8434_1)
        return key
    table = ORFS if system == "ORFS" else JIC
    try:
        dash = int(str(size).replace("-", "").strip())
    except ValueError:
        raise unknown(f"{system} dash size", size, [f"-{d}" for d in table]) from None
    if dash not in table:
        raise unknown(f"{system} dash size", size, [f"-{d}" for d in table])
    return dash


def fitting_sizes(system: str) -> List[Any]:
    s = _norm_system(system)
    return list({"24DEG": ISO_8434_1, "ORFS": ORFS, "JIC": JIC}[s])


@dataclass
class EndDims:
    """A tube-fitting end resolved to the dimensions the parts use (mm)."""

    system: str
    size: Any
    od: float
    thread: str
    pressure_bar: float
    nut_af: float
    thread_len: float  # male thread length from the body face
    length: float  # body face to sealing plane
    flow_r: float
    standard: str
    estimated: List[str] = field(default_factory=list)
    extra: Dict[str, float] = field(default_factory=dict)

    @property
    def spec(self):
        return thread_spec(self.thread)


def end_dims(system: str, size: Any) -> EndDims:
    """Resolve a tube-fitting end (``("24DEG", "L12")``, ``("ORFS", -8)``,
    ``("JIC", -8)``)."""
    s = _norm_system(system)
    k = _norm_size(s, size)
    if s == "24DEG":
        od, thread, bar, _ = ISO_8434_1[k]
        spec = thread_spec(thread)
        Lt = round(0.75 * spec.major + 3.0, 2)
        c = round(0.18 * od + 1.5, 3)
        e = EndDims(
            system=s, size=k, od=float(od), thread=thread, pressure_bar=float(bar),
            nut_af=float(NUT24_AF[k]), thread_len=Lt, length=Lt,
            flow_r=round((od - 2 * max(1.5, 0.12 * od)) / 2, 3),
            standard="ISO 8434-1 (DIN 2353 / DIN 3861)", estimated=[ESTIMATED_24],
        )  # fmt: skip
        e.extra = {
            "cone": c,
            "mouth_r": round(od / 2 + c * TAN12, 3),
            "stop": float(TUBE_STOP24[k]),
            "ring_len": round(0.55 * od + 4.0, 2),
        }
        return e
    if s == "ORFS":
        d = ORFS[k]
        spec = thread_spec(d["thread"])
        name, rid, cs = oring_dims(d["oring"])
        face_r = round(spec.minor_internal / 2 - 0.15, 3)
        g = gland(cs, "face")
        w = round(min(g.width, face_r - rid / 2 - 0.4), 3)
        Lt = round(0.55 * spec.major + 3.0, 2)
        e = EndDims(
            system=s, size=k, od=d["tube_od"], thread=d["thread"],
            pressure_bar=float(d["pressure_bar"]), nut_af=d["nut_af"],
            thread_len=Lt, length=round(Lt + 1.5, 2),
            flow_r=round(min(rid / 2 - 0.75, 0.36 * d["tube_od"]), 3),
            standard="SAE J1453 / ISO 8434-3", estimated=[ESTIMATED_ORFS_JIC],
        )  # fmt: skip
        e.extra = {"face_r": face_r, "groove_r": rid / 2, "groove_w": w,
                   "groove_d": g.depth, "oring_cs": cs, "oring_id": rid}  # fmt: skip
        e.extra["oring"] = 0.0
        e.__dict__["oring_name"] = name
        return e
    d = JIC[k]
    spec = thread_spec(d["thread"])
    Lt = round(0.8 * spec.major + 2.0, 2)
    flow_r = round(0.33 * d["tube_od"], 3)
    r0 = round(spec.minor_external / 2 - 1.2, 3)
    r_tip = round(flow_r + 0.8, 3)
    nose = round((r0 - r_tip) / TAN37, 3)
    e = EndDims(
        system=s, size=k, od=d["tube_od"], thread=d["thread"],
        pressure_bar=float(d["pressure_bar"]), nut_af=d["nut_af"], thread_len=Lt,
        length=round(Lt + nose, 3), flow_r=flow_r, standard="SAE J514 (37 deg flare)",
        estimated=[ESTIMATED_ORFS_JIC],
    )  # fmt: skip
    e.extra = {"r0": r0, "r_tip": r_tip, "nose": nose}
    return e


def stud_for(system: str, size: Any, port_type: str) -> Any:
    """Default stud size for a tube-fitting size: ISO 6149 per ISO 8434-1
    Table 1; BSPP / ORB / NPTF by the usual catalogue pairing."""
    e = end_dims(system, size)
    pt = str(port_type).upper()
    if pt == "ISO6149":
        if e.system == "24DEG":
            return ISO_8434_1[e.size][3]
        for k, v in ISO_8434_1.items():
            if k.startswith("S") and v[0] >= e.od - 0.5:
                return v[3]
        return "M48x2"
    if pt == "BSPP":
        if e.system == "24DEG":
            return _BSPP_FOR[e.size]
        for od, g in (
            (7, "1/8"),
            (10, "1/4"),
            (13, "3/8"),
            (16.5, "1/2"),
            (20, "3/4"),
            (26, "1"),
            (33, "1-1/4"),
            (39, "1-1/2"),
            (52, "2"),
        ):
            if e.od <= od:
                return g
    if pt == "ORB":
        if e.system in ("ORFS", "JIC"):
            return int(e.size)
        for od, dash in _ORB_FOR_OD:
            if e.od <= od:
                return dash
    if pt == "NPTF":
        for od, s in _NPTF_FOR_OD:
            if e.od <= od:
                return s
    raise unknown("stud port type", port_type, ["ISO6149", "ORB", "BSPP", "NPTF"])


# --------------------------------------------------------------------------- #
# Body
# --------------------------------------------------------------------------- #


def _rating(e: EndDims, stud_spec) -> float:
    if stud_spec is None:
        return e.pressure_bar
    return min(e.pressure_bar, stud_spec.pressure_bar)


@part(
    category="Hydraulics/Tube fittings",
    name="Tube fitting body",
    standard="ISO 8434-1 (24 deg cone) / ISO 8434-3, SAE J1453 (ORFS) / SAE J514 (JIC 37 deg)",
    description="Fitting body with the system's real male ends (24 deg cone + tube stop, ORFS seal face + O-ring groove, or 37 deg flare nose): straight, stud (GE), elbow, tee or bulkhead.",
    configurations={
        "24 deg L12 straight": dict(system="24DEG", size="L12", shape="straight"),
        "24 deg L12 GE, ISO 6149 stud": dict(
            system="24DEG", size="L12", shape="stud", stud="ISO6149"
        ),
        "24 deg S16 elbow": dict(system="24DEG", size="S16", shape="elbow"),
        "24 deg L15 tee": dict(system="24DEG", size="L15", shape="tee"),
        "24 deg L12 bulkhead": dict(system="24DEG", size="L12", shape="bulkhead"),
        "ORFS -8 straight, ORB stud": dict(
            system="ORFS", size="-8", shape="stud", stud="ORB"
        ),
        "ORFS -12 tee": dict(system="ORFS", size="-12", shape="tee"),
        "JIC -8 elbow": dict(system="JIC", size="-8", shape="elbow"),
        "JIC -6 stud, NPTF": dict(system="JIC", size="-6", shape="stud", stud="NPTF"),
        "24 deg L10 GE, BSPP": dict(
            system="24DEG", size="L10", shape="stud", stud="BSPP"
        ),
    },
    example={"system": "24DEG", "size": "L12", "shape": "stud", "stud": "ISO6149"},
)
class TubeFittingBody(HydraulicPart):
    """A tube-fitting body (frames: module doc).

    Every male end is the system's real end (module doc). Ends carry a
    :class:`~.interfaces.FittingEnd` (male, rated ``pressure_bar``), a
    :class:`~.interfaces.SealSeat` (``<end>_seat``) and, for 24 degree ends,
    the :class:`~.interfaces.TubeSocket` (``<end>_tube``, depth = tube stop).
    A stud end carries :class:`~.interfaces.StudEnd` ``stud`` (seating face,
    +Z toward the port); ISO 6149 / ORB studs have the O-ring undercut.

    Sources: ISO 8434-1:2018 Table 1 (nut thread, pressure, ISO 6149 stud),
    SAE J1453 / J514 thread per dash size. Estimated: body hex = nut A/F
    (square forged block of that size for elbows / tees), hex length
    0.5 A/F + 2, male thread lengths, flow bores, the 24 degree cone depth
    and tube-stop depths, ORFS pilot, JIC nose base, bulkhead thread length
    (1.6 x thread major), stud thread length (port full-thread depth - 1);
    BSPP studs are the plain-shoulder form (ISO 1179-4 type B face).

    Args:
        system: 24DEG (ISO 8434-1), ORFS (SAE J1453) or JIC (SAE J514 37 deg).
        size: 24DEG: L6 .. L42 / S6 .. S38; ORFS -4 .. -24; JIC -4 .. -32.
        shape: straight, stud (GE / male connector), elbow, tee or bulkhead.
        stud: stud end port type (shape=stud): ISO6149, ORB, BSPP or NPTF.
        stud_size: stud size (default: the matching size, see ``stud_for``).
        material: steel (zinc-plated) or stainless steel.
    """

    MATERIAL: ClassVar[str] = "zinc-plated steel"

    def __init__(
        self,
        system: OneOf[list(SYSTEMS)] = "24DEG",
        size: str = "L12",
        shape: OneOf[list(SHAPES)] = "straight",
        stud: OneOf[["ISO6149", "ORB", "BSPP", "NPTF"]] = "ISO6149",
        stud_size: Optional[str] = None,
        material: OneOf[["zinc-plated steel", "stainless steel"]] = "zinc-plated steel",
    ):
        self._init_tracking(material)
        e = end_dims(system, size)
        shape = str(shape).lower()
        if shape not in SHAPES:
            raise unknown("fitting shape", shape, SHAPES)
        self.end, self.shape, self.system, self.size = e, shape, e.system, e.size
        self.estimated = list(e.estimated)
        af = e.nut_af
        stud_spec = None
        if shape == "stud":
            stud_spec = port_spec(
                stud,
                (
                    stud_size
                    if stud_size is not None
                    else stud_for(e.system, e.size, stud)
                ),
            )
            self.estimated.append(ESTIMATED_STUD_RATINGS)
            af = max(af, round(stud_spec.major * 1.15 + 3, 0))
        self.stud_spec = stud_spec
        self.pressure_bar = _rating(e, stud_spec)
        self.af = af
        if shape in ("elbow", "tee"):
            a = af
            h = a / 2
            coords, area = rect_coords(a, a)
            self.prism(coords, -h, h, area=area)
            ends = (
                [("a", (0, 0, 1))]
                + [("b", (1, 0, 0))]
                + ([("c", (-1, 0, 0))] if shape == "tee" else [])
            )
            for name, ax in ends:
                self._male_end(name, ax, h)
            r = e.flow_r
            # cross-drilled bores from the block centre to each face
            for name, ax in ends:
                self.drill(tuple(h * c for c in ax), ax, r, h)
            # the bores overlap at the centre: give the double-cut back
            if shape == "elbow":
                self._track(steinmetz_quarter(r))
            else:  # run b + c is one through bore; branch a meets it
                self._track(2 * steinmetz_quarter(r))
            self.half = h
        else:
            hl = round(0.5 * af + 2.0, 2)
            h = hl / 2
            coords, area = hex_coords(af, rot_deg=30.0)
            self.prism(coords, -h, h, area=area)
            self._male_end("a", (0, 0, 1), h)
            if shape == "stud":
                self._stud_end(stud_spec, h)
            elif shape == "bulkhead":
                self._male_end("b", (0, 0, -1), h, extra=round(1.6 * e.spec.major, 1))
            else:
                self._male_end("b", (0, 0, -1), h)
            self.drill((0, 0, h), (0, 0, 1), e.flow_r, hl)
            self.half = h
        self.paint(COLOURS["zinc"] if "zinc" in material else COLOURS["steel"])

    # -- ends ------------------------------------------------------------- #
    def _male_end(self, name: str, ax, t0: float, extra: float = 0.0) -> None:
        """Male end along unit ``ax`` starting at distance ``t0`` from the
        centre; ``extra`` = additional thread length (bulkhead)."""
        e = self.end
        spec = e.spec
        pos = tuple(t0 * c for c in ax)
        Lt = e.thread_len + extra
        L = e.length + extra
        if e.system == "24DEG":
            self.external_thread(spec, 0.0, Lt, anchor=name, pos=pos, axis=ax)
            x = e.extra
            stop, c, Rm = x["stop"], x["cone"], x["mouth_r"]
            self.revolve(
                [(0, 0), (e.flow_r, 0), (e.flow_r, L - stop), (e.od / 2, L - stop),
                 (e.od / 2, L - c), (Rm, L), (0, L)],
                pos, ax, cut=True,
            )  # fmt: skip
        elif e.system == "ORFS":
            x = e.extra
            self.external_thread(spec, 0.0, Lt, anchor=name, pos=pos, axis=ax)
            fr = x["face_r"]
            self.tube(fr, 0.0, Lt, L, pos=pos, axis=ax)
            gi, gw, gd = x["groove_r"], x["groove_w"], x["groove_d"]
            self.revolve(
                [(gi, L - gd), (gi + gw, L - gd), (gi + gw, L), (gi, L)],
                pos,
                ax,
                cut=True,
            )
            self.drill(tuple(p + L * c for p, c in zip(pos, ax)), ax, e.flow_r, L)
        else:
            x = e.extra
            self.external_thread(spec, 0.0, Lt, anchor=name, pos=pos, axis=ax)
            r0, rt, nose = x["r0"], x["r_tip"], x["nose"]
            self.revolve([(0, Lt), (r0, Lt), (rt, Lt + nose), (0, Lt + nose)], pos, ax)
            self.drill(tuple(p + L * c for p, c in zip(pos, ax)), ax, e.flow_r, L)
        tip = tuple(p + L * c for p, c in zip(pos, ax))
        rating = e.pressure_bar if self.stud_spec is None else self.pressure_bar
        self.add_interface(
            FittingEnd(
                system=e.system, size=str(e.size), gender="male", pressure_bar=rating
            ),
            self.anchor_at(name, tip, ax),
        )
        self.add_interface(
            SealSeat(system=e.system, size=str(e.size)),
            self.anchor_at(f"{name}_seat", tip, ax),
        )
        if e.system == "24DEG":
            self.add_interface(
                TubeSocket(system=e.system, od=e.od, depth=e.extra["stop"]),
                self.anchor_at(f"{name}_tube", tip, ax),
            )
        if e.system == "ORFS":
            gd = e.extra["groove_d"]
            groove = tuple(p + (L - gd) * c for p, c in zip(pos, ax))
            self.add_interface(
                SealSeat(system="oring", size=e.__dict__["oring_name"]),
                self.anchor_at(f"{name}_oring", groove, ax),
            )
        ends = self.__dict__.setdefault("end_names", [])
        ends.append(name)

    def _stud_end(self, ps, h: float) -> None:
        """Stud end along -Z from the hex bottom (z = -h)."""
        spec = thread_spec(ps.thread)
        L = round(max(ps.thread_depth - 1.0, 4 * spec.pitch), 2)
        pos, ax = (0, 0, -h), (0, 0, -1)
        rr = spec.minor_external / 2
        if ps.port_type in ("ISO6149", "ORB"):
            # O-ring undercut next to the shoulder (stud-end gland: the ring
            # seats in the port's counterbore).
            cs = ps.oring[2]
            u = round(1.35 * cs, 2)
            r_u = ps.oring[1] / 2
            self.revolve([(0, 0), (r_u, 0), (r_u, u), (0, u)], pos, ax)
            self.external_thread(
                spec, u, L - u, anchor="stud", pos=pos, axis=ax, relief=False
            )
            self.add_interface(
                SealSeat(system="oring", size=ps.oring[0]),
                self.anchor_at("stud_oring", (0, 0, -h), (0, 0, -1)),
            )
        else:
            self.external_thread(
                spec, 0.0, L, anchor="stud", pos=pos, axis=ax, relief=False
            )
        self.drill((0, 0, -h - L), (0, 0, -1), min(self.end.flow_r, rr - 1.0), L)
        self.add_interface(
            StudEnd(port_type=ps.port_type, size=str(ps.size), thread=ps.thread,
                    pressure_bar=ps.pressure_bar),
            self.anchor_at("stud_face", (0, 0, -h), (0, 0, -1)),
        )  # fmt: skip
        self.stud_length = L

    def __bom__(self):
        stud = (
            f" x {self.stud_spec.thread} {self.stud_spec.port_type}"
            if self.stud_spec
            else ""
        )
        return bom(
            self,
            designation=f"{self.system} {self.shape} body {self.size}{stud} PN{self.pressure_bar:g}",
            standard=self.end.standard,
            category="Hydraulics/Tube fittings",
        )


# --------------------------------------------------------------------------- #
# Nuts, rings, sleeves
# --------------------------------------------------------------------------- #


def _sleeve_dims(e: EndDims) -> Dict[str, float]:
    """Geometry of the sealing element behind the sealing plane (s > 0)."""
    if e.system == "24DEG":
        Rm = e.extra["mouth_r"]
        ring_len = e.extra["ring_len"]
        engage = 0.6 * e.extra["cone"]
        r_max = Rm + 0.6
        return {"front": -engage, "rear": -engage + ring_len, "r_max": r_max}
    if e.system == "ORFS":
        return {"front": 0.0, "flange": 2.5, "flange_r": e.extra["face_r"],
                "rear": 2.5 + 0.6 * e.od + 4.0, "shank_r": e.od / 2 + 1.2}  # fmt: skip
    spec = e.spec
    r_s1 = spec.minor_internal / 2 - 0.6
    return {"front": -e.extra["nose"], "flange": 2.0, "flange_r": r_s1,
            "rear": 2.0 + 0.5 * e.od + 4.0, "shank_r": e.od / 2 + 1.5}  # fmt: skip


@part(
    category="Hydraulics/Tube fittings",
    name="Tube nut",
    standard="ISO 8434-1 / DIN 3870 (24 deg), SAE J1453 (ORFS), SAE J514 (JIC)",
    description="Hex tube nut with the internal thread (cosmetic), the relief over the ring / sleeve and the rear wall that loads it.",
    configurations={
        "24 deg L12": dict(system="24DEG", size="L12"),
        "24 deg S20": dict(system="24DEG", size="S20"),
        "ORFS -8": dict(system="ORFS", size="-8"),
        "JIC -8": dict(system="JIC", size="-8"),
    },
)
class TubeNut(HydraulicPart):
    """Tube nut. Frame: origin on the sealing plane of the made-up joint,
    +Z away from the body; ``body`` (:class:`~.interfaces.FittingEnd`,
    female) faces the body end.

    Sources: thread per system (ISO 8434-1 Table 1 / SAE J1453 / SAE J514);
    24 degree A/F per DIN 3870. Estimated: nut height (thread engagement
    from 1 mm behind the body hex to the sealing plane + ring / sleeve
    length + rear wall 0.12 A/F + 1.5); ORFS / JIC A/F (vendor catalogue);
    30 degree chamfers on both hex faces.

    Args:
        system: 24DEG, ORFS or JIC.
        size: L6 .. S38 / ORFS -4 .. -24 / JIC -4 .. -32.
    """

    MATERIAL: ClassVar[str] = "zinc-plated steel"

    def __init__(self, system: OneOf[list(SYSTEMS)] = "24DEG", size: str = "L12"):
        self._init_tracking()
        e = end_dims(system, size)
        spec = e.spec
        sl = _sleeve_dims(e)
        front = -(e.length - 1.0)  # nut front face, 1 mm off the body hex
        thread_end = -(e.length - e.thread_len) if e.system != "24DEG" else 0.0
        if e.system == "24DEG":
            relief_r = sl["r_max"] + 0.2
            wall0 = sl["rear"] + 0.2
            bore_r = e.od / 2 + 0.25
        else:
            relief_r = sl["flange_r"] + 0.3
            wall0 = sl["flange"]
            bore_r = sl["shank_r"] + 0.3
        wall = round(0.12 * e.nut_af + 1.5, 2)
        rear = wall0 + wall
        af = e.nut_af
        coords, area = hex_coords(af, rot_deg=30.0)
        self.prism(coords, front, rear, area=area)
        # bores: internal thread (minor), relief, rear wall bore
        rm = spec.minor_internal / 2
        if relief_r >= spec.major / 2 + 0.3 or bore_r >= relief_r:
            raise ValueError(
                f"TubeNut {e.system} {e.size}: inconsistent bores ({bore_r:.2f} / {relief_r:.2f})"
            )
        self.revolve(
            [(0, front), (spec.major / 2 + 0.3, front), (rm, front + (spec.major / 2 + 0.3 - rm)),
             (rm, thread_end), (relief_r, thread_end), (relief_r, wall0), (bore_r, wall0),
             (bore_r, rear), (0, rear)],
            cut=True,
        )  # fmt: skip
        # 30 degree corner chamfers (hex corners only; not tracked)
        R = af / math.sqrt(3)
        c = (R - af / 2) * math.tan(math.radians(30))
        for z0, z1 in ((front, front + c), (rear, rear - c)):
            self.revolve(
                [(af / 2, z0), (R + 0.01, z0), (R + 0.01, z1)], cut=True, track=False
            )
        self.record_thread("body", spec, "internal", thread_end - front)
        self.add_interface(
            FittingEnd(
                system=e.system,
                size=str(e.size),
                gender="female",
                pressure_bar=e.pressure_bar,
            ),
            self.anchor_at("body", (0, 0, 0), (0, 0, -1), (1, 0, 0)),
        )
        self.end, self.af, self.height = e, af, rear - front
        self.front, self.rear = front, rear
        self.estimated = list(e.estimated)
        self.paint(COLOURS["zinc"])

    def __bom__(self):
        return bom(self, designation=f"{self.end.system} nut {self.end.size} {self.end.thread}",
                   standard=self.end.standard, category="Hydraulics/Tube fittings")  # fmt: skip


@part(
    category="Hydraulics/Tube fittings",
    name="Cutting ring (24 deg)",
    standard="ISO 8434-1 / DIN 3861",
    description="Progressive cutting ring: bore = tube OD, 24 deg front cone that seats in the body cone, rear bevel loaded by the nut.",
    configurations={
        "L12": dict(size="L12"),
        "S16": dict(size="S16"),
        "L42": dict(size="L42"),
    },
)
class CuttingRing(HydraulicPart):
    """24 degree cutting ring (frame: origin on the cone mouth plane, +Z away
    from the body; ``seat`` (:class:`~.interfaces.SealElement`) faces the
    body).

    The front outside is the 12 degree half-angle cone that lands in the
    body cone 0.6 x cone depth deep; behind the mouth it rises at 12 degrees
    to 0.6 mm over the mouth radius, then runs cylindrical to a 45 degree
    rear bevel. Estimated: ring length 0.55 OD + 4 mm, engagement depth;
    the internal cutting edges (they bite into the tube on make-up) are not
    modelled: the bore is the tube OD.

    Args:
        size: ISO 8434-1 size, L6 .. L42 / S6 .. S38.
    """

    MATERIAL: ClassVar[str] = "zinc-plated steel"

    def __init__(self, size: OneOf[list(ISO_8434_1)] = "L12"):
        self._init_tracking()
        e = end_dims("24DEG", size)
        sl = _sleeve_dims(e)
        Rm, r_max = e.extra["mouth_r"], sl["r_max"]
        f, rear = sl["front"], sl["rear"]
        rb = e.od / 2
        r_front = Rm + f * TAN12  # f < 0: inside the cone
        rise = (r_max - Rm) / TAN12
        bevel = min(0.6 * (r_max - rb), 0.25 * (rear - f))
        self.revolve(
            [(rb, f), (r_front, f), (Rm, 0.0), (r_max, rise), (r_max, rear - bevel),
             (r_max - bevel, rear), (rb, rear)]
        )  # fmt: skip
        self.add_interface(SealElement(system="24DEG", size=str(e.size)),
                           self.anchor_at("seat", (0, 0, 0), (0, 0, -1), (1, 0, 0)))  # fmt: skip
        self.add_interface(TubeSocket(system="ring", od=e.od, depth=0.0),
                           self.anchor_at("tube", (0, 0, rear), (0, 0, 1), (1, 0, 0)))  # fmt: skip
        self.end, self.length = e, rear - f
        self.estimated = list(e.estimated)
        self.paint(COLOURS["zinc"])

    def __bom__(self):
        return bom(self, designation=f"Cutting ring {self.end.size}", standard="DIN 3861",
                   category="Hydraulics/Tube fittings")  # fmt: skip


class _Sleeve(HydraulicPart):
    """Shared ORFS / JIC sleeve: front (s < 0 for JIC) seat, flange, shank;
    tube socket in the rear."""

    MATERIAL: ClassVar[str] = "steel"
    SYSTEM: ClassVar[str] = "ORFS"

    def _build(self, size) -> None:
        self._init_tracking()
        e = end_dims(self.SYSTEM, size)
        sl = _sleeve_dims(e)
        fl, fr, rear, sr = sl["flange"], sl["flange_r"], sl["rear"], sl["shank_r"]
        sock = rear - fl - 1.5
        bore = e.flow_r
        if e.system == "ORFS":
            outer = [(bore, 0.0), (fr, 0.0), (fr, fl), (sr, fl), (sr, rear),
                     (e.od / 2, rear), (e.od / 2, rear - sock), (bore, rear - sock)]  # fmt: skip
        else:
            r0, rt, nose = e.extra["r0"], e.extra["r_tip"], e.extra["nose"]
            # internal 37 deg seat sits on the nose (the flared tube end is
            # merged into the sleeve)
            outer = [(r0, -nose), (fr, -nose), (fr, fl), (sr, fl), (sr, rear),
                     (e.od / 2, rear), (e.od / 2, rear - sock), (bore, rear - sock),
                     (bore, 0.0), (rt, 0.0)]  # fmt: skip
        self.revolve(outer)
        self.add_interface(SealElement(system=e.system, size=str(e.size)),
                           self.anchor_at("seat", (0, 0, 0), (0, 0, -1), (1, 0, 0)))  # fmt: skip
        self.add_interface(TubeSocket(system=e.system, od=e.od, depth=sock),
                           self.anchor_at("tube", (0, 0, rear), (0, 0, 1), (1, 0, 0)))  # fmt: skip
        self.end, self.length = e, rear
        self.estimated = list(e.estimated)
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(self, designation=f"{self.SYSTEM} sleeve -{self.end.size}",
                   standard=self.end.standard, category="Hydraulics/Tube fittings")  # fmt: skip


@part(
    category="Hydraulics/Tube fittings",
    name="ORFS braze sleeve",
    standard="SAE J1453 / ISO 8434-3",
    description="O-ring face seal braze sleeve: flat sealing flange on the body's seal face, shank with the tube socket.",
    configurations={"-8": dict(size="-8"), "-16": dict(size="-16")},
)
class ORFSSleeve(_Sleeve):
    """ORFS braze sleeve (frame: origin on the seal face, +Z away from the
    body). Estimated: flange 2.5 mm thick at the body face diameter, shank
    0.6 OD + 4 mm long at OD + 2.4 mm.

    Args:
        size: ORFS dash size -4 .. -24.
    """

    SYSTEM: ClassVar[str] = "ORFS"

    def __init__(self, size: OneOf[[f"-{d}" for d in ORFS]] = "-8"):
        self._build(size)


@part(
    category="Hydraulics/Tube fittings",
    name="JIC sleeve (with flare)",
    standard="SAE J514 (37 deg flare)",
    description="37 deg flare sleeve with the flared tube end merged: internal 37 deg seat on the nose, shoulder loaded by the nut, tube socket.",
    configurations={"-8": dict(size="-8"), "-16": dict(size="-16")},
)
class JICSleeve(_Sleeve):
    """JIC sleeve (frame: origin on the nose tip plane, +Z away from the
    body). The flared tube end is merged into the sleeve (its 37 degree
    seat is the flare's inside). Estimated: sleeve shoulder 2 mm, shank
    0.5 OD + 4 mm.

    Args:
        size: JIC dash size -4 .. -32.
    """

    SYSTEM: ClassVar[str] = "JIC"

    def __init__(self, size: OneOf[[f"-{d}" for d in JIC]] = "-8"):
        self._build(size)


@part(
    category="Hydraulics/Tube fittings",
    name="Bulkhead lock nut",
    standard="ISO 8434-1 / SAE J514",
    description="Hex lock nut for bulkhead connectors (internal thread = the bulkhead body thread).",
    configurations={
        "24 deg L12": dict(system="24DEG", size="L12"),
        "JIC -8": dict(system="JIC", size="-8"),
    },
)
class BulkheadLockNut(HydraulicPart):
    """Bulkhead lock nut (frame: bearing face on z = 0, +Z out of the other
    face). Estimated: height 0.5 x thread major + 2, A/F = nut A/F.

    Args:
        system: 24DEG, ORFS or JIC.
        size: tube-fitting size.
    """

    MATERIAL: ClassVar[str] = "zinc-plated steel"

    def __init__(self, system: OneOf[list(SYSTEMS)] = "24DEG", size: str = "L12"):
        self._init_tracking()
        e = end_dims(system, size)
        spec = e.spec
        m = round(0.5 * spec.major + 2.0, 2)
        coords, area = hex_coords(e.nut_af, rot_deg=30.0)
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
        self.record_thread("face", spec, "internal", m)
        self.anchor_at("face", (0, 0, 0), (0, 0, -1), (1, 0, 0))
        self.end, self.height = e, m
        self.paint(COLOURS["zinc"])

    def __bom__(self):
        return bom(self, designation=f"Bulkhead lock nut {self.end.thread}",
                   category="Hydraulics/Tube fittings")  # fmt: skip


# --------------------------------------------------------------------------- #
# Made-up fitting
# --------------------------------------------------------------------------- #


@assembly(
    category="Hydraulics/Tube fittings",
    name="Tube fitting (made up)",
    standard="ISO 8434-1 / ISO 8434-3, SAE J1453 / SAE J514",
    description="A fitting body with a nut and cutting ring (24 deg) or sleeve (+ face O-ring for ORFS) on every tube end and the stud O-ring, all placed by connect.",
    configurations={
        "24 deg L12 straight": dict(system="24DEG", size="L12", shape="straight"),
        "24 deg L12 GE, ISO 6149": dict(
            system="24DEG", size="L12", shape="stud", stud="ISO6149"
        ),
        "24 deg S20 tee": dict(system="24DEG", size="S20", shape="tee"),
        "ORFS -8 elbow": dict(system="ORFS", size="-8", shape="elbow"),
        "JIC -8 GE, ORB": dict(system="JIC", size="-8", shape="stud", stud="ORB"),
        "24 deg L15 bulkhead": dict(system="24DEG", size="L15", shape="bulkhead"),
    },
    featured=True,
    example={"system": "24DEG", "size": "L12", "shape": "elbow"},
)
class TubeFitting(Assembly):
    """A made-up tube fitting. Exposes, per tube end ``a`` / ``b`` / ``c``,
    the :class:`~.interfaces.TubeSocket` ``<end>`` (connect a tube's
    ``TubeEnd``), ``stud`` (:class:`~.interfaces.StudEnd`) for stud shapes,
    and the bare male :class:`~.interfaces.FittingEnd` of every end listed
    in ``open_ends`` (no nut: for a hose swivel).

    Args:
        system: 24DEG, ORFS or JIC.
        size: tube-fitting size.
        shape: straight, stud, elbow, tee or bulkhead.
        stud: stud port type for shape=stud.
        stud_size: stud size (default: the matching size).
        open_ends: comma-separated ends left without nut (e.g. "b").
    """

    def __init__(
        self,
        system: OneOf[list(SYSTEMS)] = "24DEG",
        size: str = "L12",
        shape: OneOf[list(SHAPES)] = "straight",
        stud: OneOf[["ISO6149", "ORB", "BSPP", "NPTF"]] = "ISO6149",
        stud_size: Optional[str] = None,
        open_ends: str = "",
    ):
        body = named(TubeFittingBody(system, size, shape, stud, stud_size), "body")
        e = body.end
        self.ground(body)
        opened = {s.strip() for s in str(open_ends).split(",") if s.strip()}
        unknown_ends = opened - set(body.end_names)
        if unknown_ends:
            raise unknown("fitting end", sorted(unknown_ends)[0], body.end_names)
        self.body, self.nuts, self.seals = body, {}, {}
        for name in body.end_names:
            if name in opened:
                self.expose(body.interface(name), as_=name)
                continue
            nut = named(TubeNut(e.system, e.size), f"nut_{name}")
            self.connect(nut.interface("body"), body.interface(name))
            if e.system == "24DEG":
                seal = named(CuttingRing(e.size), f"ring_{name}")
                self.connect(seal.interface("seat"), body.interface(f"{name}_seat"))
                self.expose(body.interface(f"{name}_tube"), as_=name)
            else:
                cls = ORFSSleeve if e.system == "ORFS" else JICSleeve
                seal = named(cls(f"-{e.size}"), f"sleeve_{name}")
                self.connect(seal.interface("seat"), body.interface(f"{name}_seat"))
                self.expose(seal.interface("tube"), as_=name)
                if e.system == "ORFS":
                    ring = named(
                        _SeatedORing(e.__dict__["oring_name"]), f"oring_{name}"
                    )
                    self.connect(
                        ring.interface("seat"), body.interface(f"{name}_oring")
                    )
            self.nuts[name], self.seals[name] = nut, seal
        if body.stud_spec is not None:
            self.expose(body.interface("stud_face"), as_="stud")
            if body.stud_spec.oring:
                ring = named(_SeatedORing(body.stud_spec.oring[0]), "stud_oring")
                self.connect(ring.interface("seat"), body.interface("stud_oring"))
        if shape == "bulkhead":
            lock = named(BulkheadLockNut(e.system, e.size), "lock_nut")
            self.lock_nut = lock
            # the lock nut sits on the bulkhead thread, 3 mm from the hex
            # (panel clamped between hex and nut): placed in the body frame
            self.ground(
                lock,
                at=(0.0, 0.0, -body.half - 3.0 - lock.height),
            )
        self.system, self.size, self.shape = e.system, e.size, shape
        self.pressure_bar = body.pressure_bar

    def __bom__(self):
        return {
            "designation": f"{self.system} {self.shape} fitting {self.size} PN{self.pressure_bar:g}",
            "explode": True,
        }


class _SeatedORing(ORing):
    """An :class:`~.ports.ORing` with a seat interface on its lower face
    (+Z down out of it), for placing it in a groove with ``connect``."""

    def __init__(self, size: str = "AS568-908"):
        super().__init__(size)
        self.add_interface(SealElement(system="oring", size=self.size),
                           self.anchor_at("seat", (0, 0, -self.cs / 2), (0, 0, -1), (1, 0, 0)))  # fmt: skip
