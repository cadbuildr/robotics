"""Cylinder calculators: force, air consumption, buckling.

* Force: ``F = p A`` (``p`` gauge pressure, ``A`` the piston area on the
  push side, the annulus ``pi/4 (D^2 - d^2)`` on the pull side), times an
  efficiency (1.0 = theoretical, as catalogues quote it: Festo DSBC-50 at
  6 bar, 1178 N advance / 990 N return).
* Air consumption: free air (ANR, 1.013 bar abs, 20 degC) per double
  stroke, ``V = (A_push + A_pull) s (p + p_atm) / p_atm`` (Boyle-Mariotte,
  isothermal), plus an optional dead volume (ports, tubes) per side.
* Buckling: Euler ``F_k = pi^2 E I / (K L)^2`` with ``I = pi d^4 / 64`` for
  the piston rod (E = 210 GPa), ``L`` the free rod length (stroke + rod
  extension) and ``K`` the effective-length factor of the mounting case
  (Euler cases: fixed-free 2, pinned-pinned 1, fixed-guided 1, fixed-pinned
  0.7, fixed-fixed 0.5). Below the Euler slenderness limit
  (``lambda = K L / (d / 4) < pi sqrt(E / sigma_y)``) the rod yields before
  it buckles; the allowable load is then the yield load. ``safety``
  divides the critical load (3.5 is a common choice for pneumatic rods,
  where the load is often not exactly axial).
"""

from __future__ import annotations

import math
from typing import Dict, Optional

__all__ = [
    "BUCKLING_CASES",
    "P_ATM_BAR",
    "air_consumption",
    "buckling_check",
    "buckling_load",
    "cylinder_force",
    "max_stroke_for_load",
]

P_ATM_BAR = 1.013
E_STEEL = 210_000.0  # N/mm2
SIGMA_Y_ROD = 400.0  # N/mm2, typical rod steel (C45 / X20Cr13 class)

BUCKLING_CASES: Dict[str, float] = {
    "fixed-free": 2.0,
    "pinned-pinned": 1.0,
    "fixed-guided": 1.0,
    "fixed-pinned": 0.7,
    "fixed-fixed": 0.5,
}


def _areas(bore: float, rod: float):
    a = math.pi / 4 * bore * bore
    return a, a - math.pi / 4 * rod * rod


def cylinder_force(
    bore: float, rod: float, pressure_bar: float, efficiency: float = 1.0
) -> Dict[str, float]:
    """Theoretical (``efficiency`` = 1) push / pull force in N at
    ``pressure_bar`` gauge: ``{"extend_n", "retract_n", "piston_area_mm2",
    "annulus_area_mm2"}``."""
    if rod >= bore:
        raise ValueError(f"cylinder_force: rod {rod} >= bore {bore}")
    if pressure_bar < 0:
        raise ValueError("cylinder_force: pressure must be >= 0 bar gauge")
    a, ann = _areas(bore, rod)
    p = pressure_bar / 10.0  # MPa = N/mm2
    return {
        "extend_n": p * a * efficiency,
        "retract_n": p * ann * efficiency,
        "piston_area_mm2": a,
        "annulus_area_mm2": ann,
    }


def air_consumption(
    bore: float,
    rod: float,
    stroke: float,
    pressure_bar: float,
    *,
    double_acting: bool = True,
    dead_volume_mm3: float = 0.0,
    cycles_per_min: Optional[float] = None,
) -> Dict[str, float]:
    """Free-air consumption per cycle (extend + retract): ``{"nl_per_cycle",
    "nl_per_min" (when ``cycles_per_min``), "compressed_cm3"}``. A
    single-acting cylinder only fills the piston side."""
    a, ann = _areas(bore, rod)
    swept = a * stroke + (ann * stroke if double_acting else 0.0)
    swept += dead_volume_mm3 * (2 if double_acting else 1)
    ratio = (pressure_bar + P_ATM_BAR) / P_ATM_BAR
    nl = swept * ratio * 1e-6  # mm3 -> l
    out = {"nl_per_cycle": nl, "compressed_cm3": swept / 1000.0}
    if cycles_per_min is not None:
        out["nl_per_min"] = nl * cycles_per_min
    return out


def buckling_load(
    rod_d: float, free_length: float, mounting: str = "pinned-pinned"
) -> float:
    """Euler critical load (N) of a steel rod of ``rod_d`` over ``free_length``."""
    K = BUCKLING_CASES[mounting]
    I = math.pi * rod_d**4 / 64.0
    Le = K * free_length
    return math.pi**2 * E_STEEL * I / (Le * Le)


def buckling_check(
    rod_d: float,
    free_length: float,
    load_n: float,
    mounting: str = "pinned-pinned",
    safety: float = 3.5,
) -> Dict[str, float]:
    """``{"ok", "K", "slenderness", "euler_n", "yield_n", "allowable_n",
    "utilisation"}`` for an axial push ``load_n`` on the rod."""
    if mounting not in BUCKLING_CASES:
        from .errors import unknown

        raise unknown("buckling mounting case", mounting, BUCKLING_CASES)
    K = BUCKLING_CASES[mounting]
    fk = buckling_load(rod_d, free_length, mounting)
    lam = K * free_length / (rod_d / 4.0)
    lam_lim = math.pi * math.sqrt(E_STEEL / SIGMA_Y_ROD)
    fy = math.pi / 4 * rod_d**2 * SIGMA_Y_ROD
    crit = fk if lam >= lam_lim else fy
    allowable = crit / safety
    return {
        "ok": load_n <= allowable,
        "K": K,
        "slenderness": lam,
        "euler_n": fk,
        "yield_n": fy,
        "allowable_n": allowable,
        "utilisation": load_n / allowable if allowable else math.inf,
    }


def max_stroke_for_load(
    rod_d: float,
    rod_extension: float,
    load_n: float,
    mounting: str = "pinned-pinned",
    safety: float = 3.5,
) -> float:
    """Longest stroke (mm) whose extended rod still carries ``load_n``
    with ``safety`` against Euler buckling."""
    K = BUCKLING_CASES[mounting]
    I = math.pi * rod_d**4 / 64.0
    L = math.sqrt(math.pi**2 * E_STEEL * I / (load_n * safety)) / K
    return max(0.0, L - rod_extension)
