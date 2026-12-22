"""Named errors. Every one is a ``ValueError`` whose message says the fix."""

from __future__ import annotations

__all__ = [
    "BendRadiusError",
    "BucklingError",
    "HydraulicsError",
    "PortMismatch",
    "PressureRatingError",
    "RoutingError",
    "StrokeError",
    "TubeSizeMismatch",
    "UnknownSize",
    "unknown",
]


class HydraulicsError(ValueError):
    """Base of every error cadbuildr-hydraulics raises on purpose."""


class UnknownSize(HydraulicsError, KeyError):
    """A bore, thread, dash size, tube OD, valve size... that is not in the
    table; the message lists the sizes that are."""

    def __str__(self) -> str:  # KeyError would repr() the message
        return str(self.args[0]) if self.args else ""


class PortMismatch(HydraulicsError):
    """A stud end, fitting end or valve face that does not fit the port /
    end / seat it is connected to (port type, thread or size differ)."""


class TubeSizeMismatch(HydraulicsError):
    """A tube whose outside diameter (or wall) does not fit the fitting."""


class PressureRatingError(HydraulicsError):
    """A component rated below the system pressure x safety factor
    (``strict=True`` on the checks helpers)."""


class BendRadiusError(HydraulicsError):
    """A tube or hose route with a bend tighter than the minimum radius."""


class StrokeError(HydraulicsError):
    """A stroke or stroke position outside what the cylinder allows."""


class BucklingError(HydraulicsError):
    """A rod load above the allowable buckling load (``strict=True``)."""


class RoutingError(HydraulicsError):
    """A route polyline the router cannot pipe (zero-length leg, reversal,
    legs too short for the bends)."""


def unknown(what: str, key: object, known: object) -> UnknownSize:
    keys = ", ".join(str(k) for k in known)  # type: ignore[union-attr]
    return UnknownSize(f"unknown {what} {key!r}; choose from {keys}")
