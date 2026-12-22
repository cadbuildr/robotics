"""Hydraulic calculators and the issue helpers the ``__checks__`` hooks use.

* :func:`tube_rating`: working pressure of an EN 10305-4 tube by the Barlow
  formula as DIN 2413 (static, case I) applies it,
  ``p = 20 * (ReH / S) * s / OD`` bar (``ReH`` MPa, ``S = 1.5``).
* :func:`flow_velocity`: mean velocity ``v = Q / A`` in a line of inside
  diameter ``d``; :func:`velocity_issue` against the limits in
  :data:`~.tables.VELOCITY_LIMITS` (suction 1.2, return 3.0, pressure 5.0
  m/s; sources in :mod:`.tables`).
* :func:`pressure_issue`: a component rating against the system pressure
  times a safety factor.
* :func:`cylinder_force`: ``F = p A`` on the piston (push) and on the
  annulus (pull).
* :func:`buckling_check`: piston-rod buckling after Euler (slenderness
  ``lambda = 4 L_k / d`` above 90) or Tetmajer below it
  (``sigma_k = 335 - 0.62 lambda`` MPa), with the free buckling length
  ``L_k = K L`` of the Euler case the mounting gives. Method and constants:
  Bosch Rexroth RE 07100 (*Hydraulic cylinders, technical information:
  buckling*), ISO/TS 13725 (*Hydraulic fluid power -- Cylinders -- Method
  for determining the buckling load*); safety factor 3.5 by default.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, Optional

from cadbuildr.foundation.checks import issue

from .errors import BucklingError, PressureRatingError, unknown
from .tables import TUBE_GRADES, TUBE_SAFETY, VELOCITY_LIMITS

__all__ = [
    "BUCKLING_CASES",
    "E_STEEL",
    "buckling_check",
    "cylinder_force",
    "flow_velocity",
    "pressure_issue",
    "tube_rating",
    "velocity_issue",
]

E_STEEL = 2.1e5  # N/mm2
LAMBDA_G = 90.0  # Euler / Tetmajer limit slenderness for rod steel

# Euler case -> effective length factor K (L_k = K L).
BUCKLING_CASES: Dict[str, float] = {
    "fixed-free": 2.0,  # case 1: rigid mount, unguided rod end
    "pinned-pinned": 1.0,  # case 2: pivot both ends (MP1 / MP3 + rod eye)
    "fixed-pinned": 0.7,  # case 3: rigid mount, guided pivoting rod end
    "fixed-fixed": 0.5,  # case 4: rigid mount, rigidly guided rod end
}


def tube_rating(
    od: float, wall: float, grade: str = "E235", safety: float = TUBE_SAFETY
) -> float:
    """Working pressure (bar) of a tube, DIN 2413 static Barlow."""
    if grade not in TUBE_GRADES:
        raise unknown("tube grade", grade, TUBE_GRADES)
    if not (0 < wall < od / 2):
        raise ValueError(f"tube wall {wall} mm impossible for OD {od} mm")
    return round(20.0 * (TUBE_GRADES[grade] / safety) * wall / od, 1)


def flow_velocity(q_lpm: float, id_mm: float) -> float:
    """Mean flow velocity (m/s) of ``q_lpm`` l/min in an ``id_mm`` bore."""
    area_m2 = math.pi * (id_mm / 1000.0) ** 2 / 4.0
    return (float(q_lpm) / 60000.0) / area_m2


def velocity_issue(
    q_lpm: Optional[float],
    id_mm: float,
    line: str,
    *,
    code: str = "hydraulics.velocity",
    components: Iterable[str] = (),
    limits: Optional[Dict[str, float]] = None,
) -> Optional[Dict[str, Any]]:
    """Issue for the flow velocity in a line (None without a flow)."""
    if q_lpm in (None, 0):
        return None
    lim = dict(VELOCITY_LIMITS)
    lim.update(limits or {})
    if line not in lim:
        raise unknown("line type", line, lim)
    v = flow_velocity(q_lpm, id_mm)
    delta = {"velocity_m_s": round(v, 2), "limit_m_s": lim[line], "id_mm": round(id_mm, 2),
             "flow_lpm": float(q_lpm)}  # fmt: skip
    if v > lim[line]:
        d_min = math.sqrt(4 * (q_lpm / 60000.0) / (math.pi * lim[line])) * 1000.0
        return issue(
            "warning" if line == "pressure" else "error",
            code,
            f"{line} line: {v:.2f} m/s at {q_lpm:g} l/min in ID {id_mm:.1f} mm > {lim[line]:g} m/s",
            components=components,
            delta=delta,
            fix=f"use a line with ID >= {d_min:.1f} mm",
        )
    return issue(
        "info",
        code,
        f"{line} line: {v:.2f} m/s <= {lim[line]:g} m/s",
        components=components,
        delta=delta,
    )


def pressure_issue(
    rating_bar: float,
    system_bar: Optional[float],
    safety: float,
    what: str,
    *,
    code: str = "hydraulics.pressure_rating",
    components: Iterable[str] = (),
    strict: bool = False,
) -> Optional[Dict[str, Any]]:
    """Issue for ``rating_bar >= system_bar * safety``."""
    if system_bar in (None, 0):
        return None
    need = float(system_bar) * float(safety)
    delta = {
        "rating_bar": float(rating_bar),
        "system_bar": float(system_bar),
        "safety": float(safety),
    }
    if rating_bar + 1e-9 < need:
        msg = f"{what} rated {rating_bar:g} bar < {system_bar:g} bar x {safety:g} = {need:g} bar"
        if strict:
            raise PressureRatingError(msg)
        return issue("error", code, msg, components=components, delta=delta,
                     fix="use a heavier series / thicker wall / higher-rated hose")  # fmt: skip
    return issue(
        "info",
        code,
        f"{what} rated {rating_bar:g} bar >= {need:g} bar",
        components=components,
        delta=delta,
    )


def cylinder_force(bore: float, rod: float, pressure_bar: float) -> Dict[str, float]:
    """Push and pull force (N) and areas (mm2) at ``pressure_bar``."""
    a_piston = math.pi * bore * bore / 4.0
    a_annulus = a_piston - math.pi * rod * rod / 4.0
    p = float(pressure_bar) / 10.0  # N/mm2
    return {
        "area_piston_mm2": round(a_piston, 2),
        "area_annulus_mm2": round(a_annulus, 2),
        "push_n": round(p * a_piston, 1),
        "pull_n": round(p * a_annulus, 1),
        "ratio": round(a_piston / a_annulus, 4),
    }


def buckling_check(
    rod_d: float,
    length: float,
    load_n: float,
    case: str = "pinned-pinned",
    safety: float = 3.5,
    strict: bool = False,
) -> Dict[str, Any]:
    """Permissible rod load (Euler / Tetmajer, see module doc).

    ``length``: the cylinder's buckling length L at full extension (pivot
    to rod eye, or mounting face to rod end)."""
    if case not in BUCKLING_CASES:
        raise unknown("buckling case", case, BUCKLING_CASES)
    K = BUCKLING_CASES[case]
    Lk = K * float(length)
    lam = 4.0 * Lk / float(rod_d)
    area = math.pi * rod_d**2 / 4.0
    if lam > LAMBDA_G:
        I = math.pi * rod_d**4 / 64.0
        fk = math.pi**2 * E_STEEL * I / (Lk**2)
        method = "Euler"
    else:
        fk = area * (335.0 - 0.62 * lam)
        method = "Tetmajer"
    allow = fk / float(safety)
    ok = float(load_n) <= allow
    res = {"ok": ok, "method": method, "K": K, "L_k_mm": round(Lk, 1), "slenderness": round(lam, 1),
           "buckling_n": round(fk, 1), "allowable_n": round(allow, 1), "load_n": float(load_n)}  # fmt: skip
    if strict and not ok:
        raise BucklingError(
            f"rod Ø{rod_d:g} buckles: {load_n:.0f} N > {allow:.0f} N allowable ({method}, L_k {Lk:.0f} mm)"
        )
    return res
