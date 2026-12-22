"""``part`` / ``assembly`` for cadbuildr-robotics: each item gets an explicit id.

* root modules (``cadbuildr.robotics.servos``, ``.legs``...):
  ``robotics:<ClassName>`` (``robotics:BusServo``);
* sub-libraries ``cadbuildr.robotics.<sub>`` (``mechanisms``, ``pneumatics``,
  ``hydraulics``): ``robotics.<sub>:<ClassName>``
  (``robotics.mechanisms:FourBar``).

Foundation derives an item id from the ``cadbuildr.libraries`` entry point
that covers its module. Those entry points exist in an installed wheel, but
not in a source-tree test run or a web-archive load, where every module here would
fall back to one ``robotics`` id space. An explicit id is the same everywhere.
"""

from __future__ import annotations

from typing import Any

from cadbuildr.foundation.library import assembly as _assembly
from cadbuildr.foundation.library import part as _part

#: Sub-packages that are libraries of their own (one entry point each).
SUB_LIBRARIES = ("mechanisms", "pneumatics", "hydraulics")


def library_id(module: str) -> str:
    """``robotics`` or ``robotics.<sub>`` for a module under ``cadbuildr.robotics``."""
    parts = module.split(".")
    if len(parts) > 2 and parts[2] in SUB_LIBRARIES:
        return f"robotics.{parts[2]}"
    return "robotics"


def _scoped(decorator: Any) -> Any:
    def wrapper(_cls: Any = None, **kwargs: Any) -> Any:
        def apply(cls: Any) -> Any:
            kwargs.setdefault("id", f"{library_id(cls.__module__)}:{cls.__name__}")
            return decorator(**kwargs)(cls)

        return apply(_cls) if _cls is not None else apply

    return wrapper


part = _scoped(_part)
assembly = _scoped(_assembly)
