"""Threaded hydraulic ports: SAE J1926-1 ORB, ISO 6149-1, ISO 1179-1 BSPP,
NPTF; O-rings.

:func:`port_spec` resolves a port type + size to a :class:`PortSpec`;
:func:`cut_port` cuts the real port into any :class:`~._geom.HydraulicPart`
at any frame and puts a :class:`~.interfaces.HydraulicPort` on it:

* **spot face** of the standard's diameter (SAE J1926 *F*, ISO 6149 *d2*
  wide, ISO 1179 *d4* type W), recessed ``SPOT_FACE_DEPTH`` (ISO 6149: its
  L3 max) so it shows;
* **O-ring counterbore**: SAE J1926 *D* x *E* tapered at *K* (12 / 15
  degrees), ISO 6149 *d5* x *L1* at *Z* (12 / 15 degrees), ISO 1179 recess
  *d3* x *L1* (cylindrical), then a 45-degree step to the thread;
* **thread**: a cosmetic internal thread (bore at the minor diameter) for
  the full-thread depth, tap drill to the standard's drill depth with a
  118-degree drill point; NPTF: a 1:16 taper bore at the minor diameter
  with a 90-degree countersink to the major diameter;
* optional **passage** (the standard's *C* / *d3* / *d2*) beyond the drill
  point, to meet a gallery.

The anchor sits on the spot-face bottom (where a stud end seats), +Z out of
the port. Dimension tables and sources: :mod:`.tables`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, ClassVar, Dict, List, Optional, Tuple

from cadbuildr.foundation import Axis, Circle, Lathe, Line, Point, Sketch, anchor_plane
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from cadbuildr.stdlib.standards.seals import AS568

from ._geom import COLOURS, HydraulicPart, bom
from .errors import unknown
from .interfaces import HydraulicPort
from .tables import (
    BSPP_STUD_BAR,
    ESTIMATED_PORTS,
    INCH,
    ISO6149_STUD_BAR,
    ISO_1179,
    ISO_6149,
    NPTF_STUD_BAR,
    NPTF_SIZES,
    ORB_STUD_BAR,
    SAE_J1926,
    SPOT_FACE_DEPTH,
)
from .threads import NPT_L1_IN, thread_spec

__all__ = [
    "ORing",
    "PORT_TYPES",
    "PortBlock",
    "PortSpec",
    "cut_port",
    "port_sizes",
    "port_spec",
]

PORT_TYPES = ("ORB", "ISO6149", "BSPP", "NPTF")
PORT_STANDARD = {
    "ORB": "SAE J1926-1 / ISO 11926-1",
    "ISO6149": "ISO 6149-1",
    "BSPP": "ISO 1179-1",
    "NPTF": "ASME B1.20.3 (NPTF)",
}


@dataclass(frozen=True)
class PortSpec:
    """A port resolved to the dimensions :func:`cut_port` machines (mm)."""

    port_type: str
    size: Any
    thread: str
    standard: str
    spot_face_d: float
    spot_face_depth: float
    counterbore_d: float
    counterbore_depth: float
    counterbore_angle: float  # half angle from the axis, degrees
    thread_depth: float
    drill_depth: float
    passage_d: float
    pressure_bar: float
    oring: Optional[Tuple[str, float, float]] = None  # (name, ID, CS)

    @property
    def minor(self) -> float:
        return thread_spec(self.thread).minor_internal

    @property
    def major(self) -> float:
        return thread_spec(self.thread).major

    def profile(self, passage_depth: float = 0.0) -> List[Tuple[float, float]]:
        """Closed (r, t) cut profile, t = 0 on the block face, t < 0 into
        the material."""
        sf, sfd = self.spot_face_d / 2, self.spot_face_depth
        rm = self.minor / 2
        t = -sfd
        pts: List[Tuple[float, float]] = [(0.0, 0.0)]
        if sf > 0 and sfd > 0:
            pts += [(sf, 0.0), (sf, t)]
        if self.port_type == "NPTF":
            spec = thread_spec(self.thread)
            p = spec.pitch
            L1 = NPT_L1_IN[str(self.size)] * INCH
            # internal thread at the opening: E1 = E0 + L1 / 16 on the pitch
            # diameter; minor = E1 - 0.8 p.
            r_face = rm + L1 / 32.0
            R = r_face + 0.8 * p
            pts += [(R, t), (r_face, t - (R - r_face))]
            depth = self.drill_depth
            pts += [(r_face - depth / 32.0, t - depth)]
            r_end = r_face - depth / 32.0
        else:
            rc = self.counterbore_d / 2
            pts += [(rc, t)]
            if self.counterbore_angle >= 44.0:  # ISO 1179 cylindrical recess
                t -= self.counterbore_depth
                pts += [(rc, t)]
            else:
                t -= self.counterbore_depth
                rc = rc - self.counterbore_depth * math.tan(
                    math.radians(self.counterbore_angle)
                )
                pts += [(rc, t)]
            # 45-degree step down to the thread minor diameter
            t -= max(rc - rm, 0.0)
            pts += [(rm, t)]
            pts += [(rm, -sfd - self.drill_depth)]
            r_end = rm
        t_end = -sfd - self.drill_depth
        rp = min(self.passage_d / 2, r_end * 0.98)
        if passage_depth > 0 and rp > 0:
            tip = (r_end - rp) * math.tan(math.radians(31))
            pts += [
                (rp, t_end - tip),
                (rp, t_end - tip - passage_depth),
                (0.0, t_end - tip - passage_depth),
            ]
        else:
            pts += [(0.0, t_end - r_end * math.tan(math.radians(31)))]
        return pts

    @property
    def depth(self) -> float:
        """Depth of the drill point below the block face."""
        rm = self.minor / 2
        return self.spot_face_depth + self.drill_depth + rm * math.tan(math.radians(31))


def _orb_dash(size: Any) -> int:
    text = (
        str(size).upper().replace("ORB", "").replace("SAE", "").replace("-", "").strip()
    )
    try:
        dash = int(text)
    except ValueError:
        raise unknown(
            "SAE J1926 dash size", size, [f"-{d}" for d in SAE_J1926]
        ) from None
    if dash not in SAE_J1926:
        raise unknown("SAE J1926 dash size", size, [f"-{d}" for d in SAE_J1926])
    return dash


def _metric_key(size: Any) -> str:
    text = (
        str(size)
        .strip()
        .replace(" ", "")
        .replace(",", ".")
        .replace("×", "x")
        .replace("X", "x")
    )
    if text not in ISO_6149:
        raise unknown("ISO 6149 port thread", size, ISO_6149)
    return text


def _pipe_size(size: Any, table, what) -> str:
    text = str(size).strip().upper().replace("BSPP", "").replace("NPTF", "")
    text = text.replace("NPT", "").replace("G", "").replace(" ", "")
    if text not in table:
        raise unknown(what, size, list(table))
    return text


def port_sizes(port_type: str) -> List[Any]:
    """The sizes a port type comes in."""
    pt = _port_type(port_type)
    return {
        "ORB": list(SAE_J1926),
        "ISO6149": list(ISO_6149),
        "BSPP": list(ISO_1179),
        "NPTF": list(NPTF_SIZES),
    }[pt]


def _port_type(port_type: str) -> str:
    key = str(port_type).upper().replace(" ", "").replace("-", "").replace("_", "")
    alias = {"SAE": "ORB", "J1926": "ORB", "ISO11926": "ORB", "SAEORB": "ORB",
             "METRIC": "ISO6149", "ISO1179": "BSPP", "G": "BSPP", "NPT": "NPTF"}  # fmt: skip
    key = alias.get(key, key)
    if key not in PORT_TYPES:
        raise unknown("port type", port_type, PORT_TYPES)
    return key


def port_spec(port_type: str, size: Any, narrow: bool = False) -> PortSpec:
    """Resolve ``("ORB", -8)``, ``("ISO6149", "M18x1.5")``, ``("BSPP",
    "1/2")``, ``("NPTF", "1/4")``; unknown sizes raise
    :class:`~.errors.UnknownSize`. ``narrow`` picks the narrow spot face
    (ISO 6149 *d2* narrow, ISO 1179 type N)."""
    pt = _port_type(port_type)
    if pt == "ORB":
        dash = _orb_dash(size)
        d = SAE_J1926[dash]
        return PortSpec(
            port_type=pt, size=dash, thread=thread_spec(d["thread"]).designation, standard=PORT_STANDARD[pt],
            spot_face_d=d["spot_face"], spot_face_depth=SPOT_FACE_DEPTH,
            counterbore_d=d["counterbore_d"], counterbore_depth=d["counterbore_depth"],
            counterbore_angle=d["cone_angle"], thread_depth=d["thread_depth"],
            drill_depth=d["drill_depth"], passage_d=d["passage"],
            pressure_bar=float(ORB_STUD_BAR[dash]),
            oring=(d["oring"], d["oring_id"], d["oring_cs"]),
        )  # fmt: skip
    if pt == "ISO6149":
        key = _metric_key(size)
        d = ISO_6149[key]
        return PortSpec(
            port_type=pt, size=key, thread=key, standard=PORT_STANDARD[pt],
            spot_face_d=d["spot_face_narrow" if narrow else "spot_face"],
            spot_face_depth=d["spot_face_depth_max"],
            counterbore_d=d["counterbore_d"], counterbore_depth=d["counterbore_depth"],
            counterbore_angle=d["cone_angle"], thread_depth=d["thread_depth"],
            drill_depth=d["drill_depth"], passage_d=d["passage"],
            pressure_bar=float(ISO6149_STUD_BAR[key]),
            oring=(d["oring"], d["oring_id"], d["oring_cs"]),
        )  # fmt: skip
    if pt == "BSPP":
        key = _pipe_size(size, ISO_1179, "ISO 1179 port size")
        d = ISO_1179[key]
        return PortSpec(
            port_type=pt, size=key, thread=d["thread"], standard=PORT_STANDARD[pt],
            spot_face_d=d["spot_face_narrow" if narrow else "spot_face"],
            spot_face_depth=SPOT_FACE_DEPTH,
            counterbore_d=d["counterbore_d"], counterbore_depth=d["counterbore_depth"],
            counterbore_angle=45.0, thread_depth=d["thread_depth"],
            drill_depth=d["drill_depth"], passage_d=d["passage"],
            pressure_bar=float(BSPP_STUD_BAR[key]),
        )  # fmt: skip
    key = _pipe_size(size, NPTF_SIZES, "NPTF port size")
    spec = thread_spec(f"{key} NPTF")
    L1 = NPT_L1_IN[key] * INCH
    L3 = 3 * spec.pitch
    return PortSpec(
        port_type=pt, size=key, thread=spec.designation, standard=PORT_STANDARD[pt],
        spot_face_d=0.0, spot_face_depth=0.0, counterbore_d=spec.major,
        counterbore_depth=0.0, counterbore_angle=45.0,
        thread_depth=round(L1 + L3, 3), drill_depth=round(L1 + L3 + spec.pitch, 3),
        passage_d=round(0.6 * spec.minor_internal, 2),
        pressure_bar=float(NPTF_STUD_BAR[key]),
    )  # fmt: skip


def cut_port(
    part: HydraulicPart,
    name: str,
    pos,
    z,
    port_type: str,
    size: Any,
    *,
    x=None,
    passage_depth: float = 0.0,
    pressure_bar: Optional[float] = None,
    narrow: bool = False,
    track: bool = True,
) -> PortSpec:
    """Machine a port into ``part`` on the face through ``pos`` with outward
    normal ``z``; anchor ``name`` (+ :class:`HydraulicPort`) on the spot
    face. ``pressure_bar`` overrides the port's rating (default: the rating
    of the matching stud end)."""
    spec = port_spec(port_type, size, narrow=narrow)
    part.revolve(spec.profile(passage_depth), pos, z, cut=True, track=track)
    seat = tuple(p - spec.spot_face_depth * c for p, c in zip(pos, _unit(z)))
    anc = part.anchor_at(name, seat, z, x)
    part.record_thread(name, thread_spec(spec.thread), "internal", spec.thread_depth)
    part.add_interface(
        HydraulicPort(
            port_type=spec.port_type,
            size=str(spec.size),
            thread=spec.thread,
            pressure_bar=float(
                pressure_bar if pressure_bar is not None else spec.pressure_bar
            ),
            name=name,
        ),
        anc,
    )
    ports = part.__dict__.setdefault("ports", {})
    ports[name] = spec
    return spec


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


# --------------------------------------------------------------------------- #
# Parts
# --------------------------------------------------------------------------- #


_PORT_CHOICES = ["ORB", "ISO6149", "BSPP", "NPTF"]


@part(
    category="Hydraulics/Ports",
    name="Port test block",
    standard="SAE J1926-1 / ISO 6149-1 / ISO 1179-1 / ASME B1.20.3",
    description="Steel block with one real threaded port on top: spot face, O-ring counterbore, cosmetic thread, drill point and an optional through passage.",
    configurations={
        "ORB -8 (3/4-16)": dict(port_type="ORB", size="-8"),
        "ISO 6149 M18x1.5": dict(port_type="ISO6149", size="M18x1.5"),
        "BSPP G1/2": dict(port_type="BSPP", size="1/2"),
        "NPTF 1/4": dict(port_type="NPTF", size="1/4"),
    },
    example={"port_type": "ISO6149", "size": "M14x1.5"},
)
class PortBlock(HydraulicPart):
    """A cube-ish steel block with one port on its top face (frame: block
    centred on Z, bottom on z = 0, port ``port`` on top, +Z up).

    Port dimensions: :func:`port_spec` (tables in :mod:`.tables`).
    Estimated: block size (spot face + 12 mm square, drill depth + 12 mm
    high); spot-face recess 0.5 mm (SAE J1926 / ISO 1179). With
    ``through=True`` the standard passage diameter is drilled through.

    Args:
        port_type: ORB (SAE J1926-1), ISO6149, BSPP (ISO 1179-1) or NPTF.
        size: dash (ORB: -2 .. -32), metric thread (ISO 6149: M8x1 .. M60x2) or pipe size (1/8 .. 2).
        through: drill the passage through the block.
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(
        self,
        port_type: OneOf[_PORT_CHOICES] = "ISO6149",
        size: str = "M14x1.5",
        through: bool = True,
    ):
        self._init_tracking()
        spec = port_spec(port_type, size)
        w = round(max(spec.spot_face_d, spec.major * 1.5) + 12.0, 1)
        h = round(spec.depth + 12.0, 1)
        self.box(-w / 2, w / 2, -w / 2, w / 2, 0.0, h)
        cut_port(self, "port", (0.0, 0.0, h), (0, 0, 1), spec.port_type, spec.size,
                 x=(1, 0, 0), passage_depth=(h if through else 0.0))  # fmt: skip
        if through:
            # The passage cut runs h past the drill point; the length below
            # z = 0 removed no material: give it back to the volume account.
            rp = min(spec.passage_d / 2, spec.minor / 2 * 0.98)
            tip = (spec.minor / 2 - rp) * math.tan(math.radians(31))
            self._track(
                math.pi * rp * rp * (spec.spot_face_depth + spec.drill_depth + tip)
            )
        self.width, self.height, self.spec = w, h, spec
        self.estimated = ["block size", ESTIMATED_PORTS]
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Port block {self.spec.standard} {self.spec.thread}",
            procurement="make",
            category="Hydraulics/Ports",
        )


def _oring_choices() -> List[str]:
    names = [d["oring"] for d in SAE_J1926.values()]
    names += [d["oring"] for d in ISO_6149.values()]
    return names


@part(
    category="Hydraulics/Ports",
    name="O-ring",
    standard="AS568 (-0xx / -9xx) / ISO 3601-1",
    description="Toroidal O-ring: AS568 dash sizes (incl. the -9xx tube-fitting boss rings of SAE J1926 and the ORFS face rings) or ISO 6149 metric ID x CS.",
    configurations={
        "AS568-908 (SAE -8 boss)": dict(size="AS568-908"),
        "AS568-014 (ORFS -8 face)": dict(size="AS568-014"),
        "15.3x2.2 (ISO 6149 M18)": dict(size="15.3x2.2"),
    },
)
class ORing(HydraulicPart):
    """O-ring torus (frame: ring centred on the origin, axis Z, mid-plane
    z = 0).

    Sizes: AS568 -0xx / -1xx / -2xx from ``cadbuildr.stdlib.standards.seals``,
    AS568 -9xx (tube fitting boss) from SAE J1926 (Parker ORD 5700 Table 4-5),
    ISO 6149-2 metric rings.

    Args:
        size: AS568-908, AS568-014, or a metric "ID x CS" such as 15.3x2.2.
        material: NBR or FKM.
    """

    MATERIAL: ClassVar[str] = "NBR"

    def __init__(
        self, size: str = "AS568-908", material: OneOf[["NBR", "FKM"]] = "NBR"
    ):
        self._init_tracking(material)
        name, i_d, cs = oring_dims(size)
        R = i_d / 2 + cs / 2
        anc = self._hidden((0, 0, 0), (0, 1, 0), (0, 0, 1))
        s = Sketch(anchor_plane(anc))
        # sketch x = part Z, sketch y = part X (z_axis (0,1,0) x x_axis (0,0,1))
        shape = Circle(Point(s, 0.0, R), cs / 2)
        self.add_operation(Lathe(shape, Axis(Line(s.origin, Point(s, 1.0, 0.0)))))
        self._track(2 * math.pi**2 * R * (cs / 2) ** 2)
        self.size, self.id, self.cs = name, i_d, cs
        self.paint(COLOURS["NBR"])

    def __bom__(self):
        return bom(self, designation=f"O-ring {self.size} {self.material}",
                   category="Hydraulics/Seals")  # fmt: skip


# AS568 sizes beyond the stdlib table (AS568: -029 = 1.487 x 0.070 in, used
# by the -24 ORFS face seal).
AS568_EXTRA = {"AS568-029": (1.487, 0.070)}


def oring_dims(size: str) -> Tuple[str, float, float]:
    """``(name, ID mm, CS mm)`` of an AS568 dash number or a metric ring."""
    text = str(size).strip().upper().replace(" ", "")
    if not text.startswith("AS568") and ("X" in text):
        a, b = text.split("X", 1)
        try:
            return f"{float(a):g}x{float(b):g}", float(a), float(b)
        except ValueError:
            raise unknown("O-ring", size, _oring_choices()) from None
    key = text if text.startswith("AS568-") else f"AS568-{text.lstrip('-')}"
    for d in SAE_J1926.values():
        if d["oring"] == key:
            return key, d["oring_id"], d["oring_cs"]
    table = dict(AS568)
    table.update(AS568_EXTRA)
    if key in table:
        i_in, cs_in = table[key]
        return key, round(i_in * INCH, 3), round(cs_in * INCH, 3)
    raise unknown("O-ring", size, _oring_choices())
