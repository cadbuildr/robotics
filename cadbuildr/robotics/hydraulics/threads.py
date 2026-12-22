"""Thread data for hydraulic ports, stud ends, tube nuts and rod ends.

Every threaded feature is described by a :class:`ThreadSpec` and recorded
on its part as a :class:`CosmeticThread` (designation, major and minor
diameter, pitch, length, internal / external). The solid shows the thread
the way a CAD "cosmetic thread" does: an external thread is a cylinder at
the **major** diameter with a lead chamfer down to the **minor** diameter;
an internal thread is a bore at the **minor** diameter with its lead-in
chamfer / O-ring counterbore at the port mouth. Helical geometry is not
modelled (see the package README, *Simplifications*).

Sources:

* metric ISO 68-1 basic profile / ISO 261 / ISO 724: external minor
  ``d3 = d - 1.22687 P``, internal minor ``D1 = d - 1.08253 P``;
* unified UN / UNF (ASME B1.1, the SAE J1926 / J514 / J1453 threads): basic
  internal minor ``D1 = D - 1.082532 P``, UNR external root
  ``d3 = D - 1.19078 P`` (``P = 1 / TPI`` in inch);
* BSP parallel G (ISO 228-1): ``d1 = d - 1.280654 P``; major diameter and
  TPI from :mod:`cadbuildr.stdlib.standards.special_threads`;
* NPTF Dryseal (ASME B1.20.3, same basic dimensions as NPT ASME B1.20.1):
  pitch diameter at the hand-tight plane ``E0 = D - (0.05 D + 1.1) p``,
  thread height ``h = 0.8 p``; hand-tight engagement ``L1`` and wrench
  make-up ``L3`` (3 turns) from ASME B1.20.1 table 2.
"""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass
from fractions import Fraction
from typing import Any, Dict

from cadbuildr.stdlib.standards.special_threads import BSP, NPT

from .errors import PortMismatch, unknown

__all__ = [
    "CosmeticThread",
    "NPT_L1_IN",
    "ThreadSpec",
    "UN_THREADS",
    "check_thread_pair",
    "thread_spec",
]

INCH = 25.4

# Unified threads used by SAE J1926 ports, SAE J514 JIC and SAE J1453 ORFS
# nuts: designation -> TPI (ASME B1.1; 12UN above 1 inch).
UN_THREADS: Dict[str, int] = {
    "5/16-24": 24, "3/8-24": 24, "7/16-20": 20, "1/2-20": 20, "9/16-18": 18,
    "5/8-18": 18, "11/16-16": 16, "3/4-16": 16, "13/16-16": 16, "7/8-14": 14,
    "1-14": 14, "1-1/16-12": 12, "1-3/16-12": 12, "1-5/16-12": 12,
    "1-7/16-12": 12, "1-5/8-12": 12, "1-11/16-12": 12, "1-7/8-12": 12,
    "2-12": 12, "2-1/2-12": 12,
}  # fmt: skip

# ASME B1.20.1 table 2: hand-tight engagement L1 (inch).
NPT_L1_IN: Dict[str, float] = {
    "1/16": 0.160, "1/8": 0.1615, "1/4": 0.2278, "3/8": 0.240, "1/2": 0.320,
    "3/4": 0.339, "1": 0.400, "1-1/4": 0.420, "1-1/2": 0.420, "2": 0.436,
}  # fmt: skip

_METRIC = re.compile(r"^\s*M\s*(\d+(?:\.\d+)?)\s*[xX×]\s*(\d+(?:\.\d+)?)\s*$")
_UN = re.compile(
    r"^\s*(\d+(?:-\d+/\d+)?|\d+/\d+)\s*-\s*(\d+)\s*(UNF|UNC|UN|UNEF)?(?:-?\dB|-?\dA)?\s*$",
    re.I,
)


def _inch(size: str) -> float:
    """``"1-5/16"`` -> 1.3125."""
    total = 0.0
    for part in size.split("-"):
        total += float(Fraction(part))
    return total


@dataclass(frozen=True)
class ThreadSpec:
    """One thread designation resolved to diameters (mm).

    ``family``: ``metric`` / ``UN`` / ``G`` (BSPP, ISO 228-1) / ``NPTF``."""

    designation: str
    family: str
    major: float
    pitch: float
    minor_external: float
    minor_internal: float
    tap_drill: float
    tapered: bool
    standard: str

    @property
    def form_angle(self) -> float:
        return 55.0 if self.family == "G" else 60.0


def thread_spec(designation: str) -> ThreadSpec:
    """Resolve ``"M14x1.5"``, ``"7/16-20 UNF"`` / ``"1-5/16-12"``, ``"G1/4"``
    / ``"BSPP 1/4"``, ``"1/4 NPTF"`` to a :class:`ThreadSpec`; unknown
    designations raise :class:`~.errors.UnknownSize`."""
    text = str(designation).strip().replace("×", "x").replace(",", ".")
    m = _METRIC.match(text)
    if m:
        d, p = float(m.group(1)), float(m.group(2))
        return ThreadSpec(
            designation=f"M{m.group(1)}x{m.group(2)}",
            family="metric",
            major=d,
            pitch=p,
            minor_external=round(d - 1.22687 * p, 3),
            minor_internal=round(d - 1.08253 * p, 3),
            tap_drill=round(d - p, 2),
            tapered=False,
            standard="ISO 261 / ISO 724",
        )
    up = text.upper().replace(" ", "")
    if "NPT" in up:
        size = up.replace("NPTF", "").replace("NPT", "")
        if size not in NPT:
            raise unknown("NPTF size", designation, NPT)
        od_in, tpi, (_, drill_in) = NPT[size]
        p_in = 1.0 / tpi
        e0 = (od_in - (0.05 * od_in + 1.1) * p_in) * INCH
        h = 0.8 * p_in * INCH
        return ThreadSpec(
            designation=f"{size} NPTF",
            family="NPTF",
            major=round(e0 + h, 3),
            pitch=round(p_in * INCH, 4),
            minor_external=round(e0 - h, 3),
            minor_internal=round(e0 - h, 3),
            tap_drill=round(drill_in * INCH, 3),
            tapered=True,
            standard="ASME B1.20.3 (Dryseal NPTF)",
        )
    m = re.match(r"^(G|BSPP)([\d/\-]+)$", up)
    if m:
        size = m.group(2)
        if size not in BSP:
            raise unknown("BSPP size", designation, BSP)
        major, tpi, drill = BSP[size]
        pitch = round(INCH / tpi, 4)
        minor = round(major - 1.280654 * pitch, 3)
        return ThreadSpec(
            designation=f"G{size}",
            family="G",
            major=major,
            pitch=pitch,
            minor_external=minor,
            minor_internal=minor,
            tap_drill=drill,
            tapered=False,
            standard="ISO 228-1",
        )
    m = _UN.match(text)
    if m:
        key = f"{m.group(1)}-{m.group(2)}"
        if key not in UN_THREADS:
            raise unknown("UN thread", designation, UN_THREADS)
        tpi = UN_THREADS[key]
        D = _inch(m.group(1)) * INCH
        P = INCH / tpi
        series = "UNF" if (tpi >= 14 and D < 26) else "UN"
        return ThreadSpec(
            designation=f"{key} {series}",
            family="UN",
            major=round(D, 3),
            pitch=round(P, 4),
            minor_external=round(D - 1.19078 * P, 3),
            minor_internal=round(D - 1.082532 * P, 3),
            tap_drill=round(D - 1.082532 * P + 0.1, 2),
            tapered=False,
            standard="ASME B1.1",
        )
    raise unknown(
        "thread",
        designation,
        ["M14x1.5", "7/16-20 UNF", "G1/4", "1/4 NPTF"],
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

    def to_json(self) -> Dict[str, Any]:
        return asdict(self)


def check_thread_pair(male: str, female: str) -> None:
    """Raise :class:`~.errors.PortMismatch` unless ``male`` screws into
    ``female`` (same family, major diameter and pitch)."""
    m, f = thread_spec(male), thread_spec(female)
    if m.family != f.family:
        raise PortMismatch(
            f"{m.designation} ({m.standard}) does not screw into {f.designation} "
            f"({f.standard}): different thread forms"
        )
    if not (
        math.isclose(m.major, f.major, abs_tol=0.01)
        and math.isclose(m.pitch, f.pitch, abs_tol=1e-3)
    ):
        raise PortMismatch(
            f"{m.designation} male thread does not fit a {f.designation} port; "
            f"use a stud end with the {f.designation} thread"
        )
