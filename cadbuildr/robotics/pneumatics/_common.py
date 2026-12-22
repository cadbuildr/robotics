"""Input validation and small shared bits."""

from __future__ import annotations

import math
from typing import Any, Mapping

from .errors import StrokeError, unknown


def pick(table: Mapping[Any, Any], key: Any, what: str) -> Any:
    """``table[key]`` accepting ``"32"`` for ``32``; named error otherwise."""
    if key in table:
        return table[key]
    for k in table:
        if str(k) == str(key).strip():
            return table[k]
    raise unknown(what, key, list(table))


def int_key(table: Mapping[Any, Any], key: Any, what: str) -> int:
    pick(table, key, what)
    for k in table:
        if str(k) == str(key).strip():
            return k
    return key


def check_stroke(stroke: Any, lo: float, hi: float, owner: str) -> float:
    try:
        s = float(stroke)
    except (TypeError, ValueError):
        raise StrokeError(
            f"{owner}: stroke must be a number of mm, got {stroke!r}"
        ) from None
    if not (lo <= s <= hi) or not math.isfinite(s):
        raise StrokeError(f"{owner}: stroke {s:g} mm outside {lo:g} .. {hi:g} mm")
    return s


def check_position(pos: Any, stroke: float, owner: str) -> float:
    try:
        p = float(pos)
    except (TypeError, ValueError):
        raise StrokeError(
            f"{owner}: stroke_position must be a number, got {pos!r}"
        ) from None
    if not (-1e-9 <= p <= stroke + 1e-9):
        raise StrokeError(
            f"{owner}: stroke_position {p:g} mm outside the stroke 0 .. {stroke:g} mm "
            "(0 = retracted)"
        )
    return min(max(p, 0.0), stroke)


def segment_area(r: float, h: float) -> float:
    """Area of the circle segment of radius r beyond the chord at distance h."""
    if h >= r:
        return 0.0
    return r * r * math.acos(h / r) - h * math.sqrt(r * r - h * h)


def bom(part: Any, **fields: Any) -> dict:
    """Common BOM-contract dict (``cadbuildr-bom`` ``BomInfo`` keys)."""
    out = {k: v for k, v in fields.items() if v is not None}
    out.setdefault("procurement", "buy")
    vol = getattr(part, "volume_mm3", None)
    if vol and "mass_kg" not in out:
        out["mass_kg"] = round(part.mass_kg, 4)
        out["mass_source"] = "computed"
        out["volume_mm3"] = round(vol, 1)
    if getattr(part, "material", None):
        out.setdefault("material", part.material)
    return out
