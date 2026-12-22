"""Named errors. Every one is a ``ValueError`` whose message says the fix."""

from __future__ import annotations

__all__ = [
    "BucklingError",
    "PartNumberError",
    "PneumaticsError",
    "StrokeError",
    "ThreadMismatch",
    "TubeSizeMismatch",
    "UnknownSize",
]


class PneumaticsError(ValueError):
    """Base of every error cadbuildr-pneumatics raises on purpose."""


class UnknownSize(PneumaticsError, KeyError):
    """A bore, thread, tube OD, valve size... that is not in the table; the
    message lists the sizes that are."""

    def __str__(self) -> str:  # KeyError would repr() the message
        return str(self.args[0]) if self.args else ""


class StrokeError(PneumaticsError):
    """A stroke or stroke position outside what the cylinder allows."""


class ThreadMismatch(PneumaticsError):
    """A male thread that does not fit the female port it is connected to."""


class TubeSizeMismatch(PneumaticsError):
    """A tube whose outside diameter is not the one the fitting takes."""


class PartNumberError(PneumaticsError):
    """A vendor part number that does not follow the catalogue grammar."""


class BucklingError(PneumaticsError):
    """A rod load above the allowable Euler buckling load (``strict=True``)."""


def unknown(what: str, key: object, known: object) -> UnknownSize:
    keys = ", ".join(str(k) for k in known)  # type: ignore[union-attr]
    return UnknownSize(f"unknown {what} {key!r}; choose from {keys}")
