"""Thread data for ports, fittings and rod ends; cosmetic thread records.

Every threaded feature of the library (cylinder rod KK, nose threads,
mounting threads RT, port threads EE, fitting threads, bulkhead nuts) is
described by a :class:`ThreadSpec` and recorded on its part as a
:class:`CosmeticThread`: designation, major and minor diameter, pitch,
length, internal or external. The solid shows the thread the way a CAD
"cosmetic thread" does: an external thread is a cylinder at the **major**
diameter with a 30 degree lead chamfer down to the **minor** diameter, an
internal thread is a bore at the **minor** (tap drill) diameter with a 90
degree countersink up to the major diameter. ``ScrewThread`` helical
geometry is available for the metric rod threads (``modeled_threads=True``
on the cylinders); pipe threads stay cosmetic.

Sources:

* metric ISO 68-1 basic profile / ISO 261 pitches / ISO 724 basic
  dimensions: external minor ``d3 = d - 1.22687 P``, internal minor
  ``D1 = d - 1.08253 P``;
* BSP parallel ``G`` (ISO 228-1) and taper ``R`` / ``Rc`` / ``Rp`` (ISO 7-1),
  55 degree Whitworth form, thread depth ``h = 0.640327 P``:
  minor ``d1 = d - 1.280654 P``; major diameters and TPI from
  :mod:`cadbuildr.stdlib.standards.special_threads`;
* NPT (ASME B1.20.1): pitch diameter at the hand-tight plane
  ``E0 = D - (0.05 D + 1.1) p`` (inches), truncated thread height
  ``h = 0.8 p``: major ``E0 + 0.8 p``, minor ``E0 - 0.8 p`` at that plane;
  hand-tight engagement ``L1`` (ASME B1.20.1 table 2) for the thread length;
* ISO 7-1 useful thread length of the taper ``R`` external thread (gauge
  length + fitting allowance).
"""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass
from typing import Any, Dict, Optional

from cadbuildr.stdlib.standards.special_threads import BSP, NPT, pipe_thread

from .errors import ThreadMismatch, unknown

__all__ = [
    "CosmeticThread",
    "METRIC_THREADS",
    "PIPE_SIZES",
    "ThreadSpec",
    "check_thread_pair",
    "thread_spec",
]

INCH = 25.4

# Metric threads used by the cylinders, mountings and bulkhead fittings:
# designation -> pitch (ISO 261 coarse and the fine pitches ISO 15552 /
# ISO 6432 / ISO 8139 / ISO 8140 call for).
METRIC_THREADS: Dict[str, float] = {
    "M3": 0.5, "M4": 0.7, "M5": 0.8, "M6": 1.0, "M8": 1.25, "M10": 1.5,
    "M12": 1.75, "M16": 2.0, "M20": 2.5, "M24": 3.0,
    "M7x0.75": 0.75, "M8x0.75": 0.75, "M8x1": 1.0, "M9x0.75": 0.75,
    "M10x1": 1.0, "M11x0.75": 0.75, "M12x1": 1.0, "M14x1": 1.0, "M16x1": 1.0,
    "M20x1": 1.0, "M22x1": 1.0, "M10x1.25": 1.25, "M12x1.25": 1.25,
    "M16x1.5": 1.5, "M20x1.5": 1.5, "M22x1.5": 1.5, "M27x2": 2.0,
    "M28x1.5": 1.5,
}  # fmt: skip

# Pipe thread sizes the fittings, ports and FRL units use.
PIPE_SIZES = ("1/8", "1/4", "3/8", "1/2")

# ISO 7-1 taper R external: useful thread length (mm) per size.
R_THREAD_LENGTH: Dict[str, float] = {
    "1/16": 6.5, "1/8": 6.5, "1/4": 9.7, "3/8": 10.1, "1/2": 13.2,
    "3/4": 14.5, "1": 16.8,
}  # fmt: skip
# ISO 228-1 G parallel: typical male thread length of a pneumatic port
# connection (ISO 16030 port depth for G connections: 1/8 8, 1/4 12, 3/8 12,
# 1/2 14 mm minus the 1 mm lead).
G_THREAD_LENGTH: Dict[str, float] = {
    "1/16": 5.0, "1/8": 7.0, "1/4": 11.0, "3/8": 11.0, "1/2": 13.0,
}  # fmt: skip
# ASME B1.20.1 table 2, hand-tight engagement L1 (inch).
NPT_L1_IN: Dict[str, float] = {
    "1/16": 0.160, "1/8": 0.1615, "1/4": 0.2278, "3/8": 0.240, "1/2": 0.320,
    "3/4": 0.339, "1": 0.400,
}  # fmt: skip

_METRIC = re.compile(r"^\s*M\s*(\d+(?:\.\d+)?)\s*(?:[xX×]\s*(\d+(?:\.\d+)?))?\s*$")


@dataclass(frozen=True)
class ThreadSpec:
    """One thread designation resolved to diameters (mm).

    ``family``: ``metric`` / ``G`` (BSPP, ISO 228-1) / ``R`` (BSPT male,
    ISO 7-1) / ``Rc`` / ``Rp`` (BSPT female) / ``NPT``. ``nominal`` is the
    size inside the family (``"1/8"``, ``"M10x1.25"``) so a G1/8 port and
    an R1/8 fitting compare equal on size."""

    designation: str
    family: str
    nominal: str
    major: float
    pitch: float
    minor_external: float
    minor_internal: float
    tap_drill: float
    tapered: bool
    standard: str

    @property
    def form_angle(self) -> float:
        return 55.0 if self.family in ("G", "R", "Rc", "Rp") else 60.0

    def male_length(self) -> float:
        """Typical male thread length (mm) of a fitting with this thread."""
        if self.family == "R":
            return R_THREAD_LENGTH.get(self.nominal, 1.5 * self.major / 2)
        if self.family == "G":
            return G_THREAD_LENGTH.get(self.nominal, 0.8 * self.major)
        if self.family == "NPT":
            return round(NPT_L1_IN.get(self.nominal, 0.3) * INCH + 3 * self.pitch, 2)
        return round(1.5 * self.major, 2)

    def port_depth(self) -> float:
        """Female port thread depth (mm): male length + one pitch, at least
        1.5 d for metric."""
        if self.family == "metric":
            return round(max(1.5 * self.major, 6.0), 2)
        return round(self.male_length() + self.pitch, 2)


def _bsp_minor(major: float, pitch: float) -> float:
    return round(major - 1.280654 * pitch, 3)


def thread_spec(designation: str) -> ThreadSpec:
    """Resolve ``"M10x1.25"``, ``"M5"``, ``"G1/8"``, ``"R1/4"``, ``"Rc3/8"``,
    ``"1/4 NPT"`` / ``"NPT1/4"`` to a :class:`ThreadSpec`; unknown
    designations raise :class:`~.errors.UnknownSize`."""
    text = str(designation).strip().replace("×", "x")
    m = _METRIC.match(text)
    if m:
        d = float(m.group(1))
        key = f"M{m.group(1)}" + (f"x{m.group(2)}" if m.group(2) else "")
        if m.group(2):
            pitch = float(m.group(2))
        elif key in METRIC_THREADS:
            pitch = METRIC_THREADS[key]
        else:
            raise unknown("metric thread", designation, METRIC_THREADS)
        return ThreadSpec(
            designation=key,
            family="metric",
            nominal=key,
            major=d,
            pitch=pitch,
            minor_external=round(d - 1.22687 * pitch, 3),
            minor_internal=round(d - 1.08253 * pitch, 3),
            tap_drill=round(d - pitch, 2),
            tapered=False,
            standard="ISO 68-1 / ISO 261",
        )
    up = text.upper().replace(" ", "")
    if up.startswith("NPT") or up.endswith("NPT"):
        size = up.replace("NPT", "")
        if size not in NPT:
            raise unknown("NPT size", designation, NPT)
        p = pipe_thread(f"{size} NPT")
        od_in, tpi = NPT[size][0], NPT[size][1]
        pitch_in = 1.0 / tpi
        e0 = (od_in - (0.05 * od_in + 1.1) * pitch_in) * INCH
        h = 0.8 * pitch_in * INCH
        return ThreadSpec(
            designation=f"{size} NPT",
            family="NPT",
            nominal=size,
            major=round(e0 + h, 3),
            pitch=round(pitch_in * INCH, 4),
            minor_external=round(e0 - h, 3),
            minor_internal=round(e0 - h, 3),
            tap_drill=p.tap_drill,
            tapered=True,
            standard="ASME B1.20.1",
        )
    m = re.match(r"^(G|RC|RP|R|BSPP|BSPT)\s*([\d/\-]+)$", up)
    if not m:
        raise unknown(
            "thread",
            designation,
            ["M5", "M10x1.25", "G1/8", "R1/4", "Rc3/8", "1/4 NPT"],
        )
    prefix, size = m.group(1), m.group(2)
    if size not in BSP:
        raise unknown("BSP size", designation, BSP)
    family = {"G": "G", "BSPP": "G", "R": "R", "BSPT": "R", "RC": "Rc", "RP": "Rp"}[
        prefix
    ]
    major, tpi, drill = BSP[size]
    pitch = round(INCH / tpi, 4)
    return ThreadSpec(
        designation=f"{family}{size}",
        family=family,
        nominal=size,
        major=major,
        pitch=pitch,
        minor_external=_bsp_minor(major, pitch),
        minor_internal=_bsp_minor(major, pitch),
        tap_drill=drill,
        tapered=family in ("R", "Rc"),
        standard="ISO 228-1" if family == "G" else "ISO 7-1",
    )


@dataclass(frozen=True)
class CosmeticThread:
    """A thread recorded on a part (the solid shows it cosmetically)."""

    anchor: str
    designation: str
    kind: str  # "external" | "internal"
    major: float
    minor: float
    pitch: float
    length: float
    standard: str
    modeled: bool = False

    def to_json(self) -> Dict[str, Any]:
        return asdict(self)


def check_thread_pair(male: str, female: str) -> Optional[str]:
    """``None`` when a ``male`` thread screws into a ``female`` port; a
    warning text for a sealing-compatible but non-ideal pair (taper R into a
    parallel G port); raises :class:`~.errors.ThreadMismatch` otherwise."""
    m, f = thread_spec(male), thread_spec(female)
    if m.nominal != f.nominal and not (
        m.family == f.family == "metric"
        and math.isclose(m.major, f.major)
        and math.isclose(m.pitch, f.pitch)
    ):
        raise ThreadMismatch(
            f"{m.designation} male thread does not fit a {f.designation} port "
            f"(sizes {m.nominal} and {f.nominal}); pick a fitting with a {f.designation} thread"
        )
    bsp = {"G", "R", "Rc", "Rp"}
    if m.family in bsp and f.family in bsp:
        if m.family == "G" and f.family in ("Rc",):
            return f"G{m.nominal} parallel male in an Rc taper port seals on the thread only partly; use an R thread"
        if m.family == "R" and f.family == "G":
            return (
                f"R{m.nominal} taper male in a G{f.nominal} parallel port seals on the "
                "thread sealant only (ISO 7-1 allows R into Rp, not G); prefer a G fitting with a sealing ring"
            )
        return None
    if m.family == f.family:
        return None
    raise ThreadMismatch(
        f"{m.designation} ({m.standard}) does not screw into {f.designation} ({f.standard}): "
        "different thread forms; use a fitting with the port's thread family"
    )
