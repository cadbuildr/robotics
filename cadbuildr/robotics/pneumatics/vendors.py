"""Vendor catalogues: Festo and SMC part numbers parsed into configurations.

``parse_part_number("DSBC-32-100-PPVA-N3")`` returns the configuration
(``{"item": "ISO15552Cylinder", "inputs": {...}, "vendor": "Festo", ...}``)
and ``from_part_number(pn)`` builds it, with the part number on the BOM
line. Only the dimension-relevant codes are interpreted; option codes the
geometry does not depend on (cushioning, sensing, seals) are kept under
``options``. Grammar subsets covered (anything else raises
:class:`~.errors.PartNumberError` naming the expected form):

Festo (dimensions: Festo DSBG / DSNU / ADN catalogues, see :mod:`.tables`;
QS bodies use the KQ2 table, Estimated):

* ``DSBC-<bore>-<stroke>-<cushion>[-<variant>...]`` ISO 15552 profile
  cylinder; cushion ``P`` / ``PPVA`` / ``PPSA``; e.g. ``DSBC-32-100-PPVA-N3``.
* ``DSNU-<bore>-<stroke>-<P|PPV|PPS>[-A]`` ISO 6432 round cylinder.
* ``ADN-<bore>-<stroke>-<I|A>-<P|PPS>[-A]`` ISO 21287 compact cylinder
  (``I`` female, ``A`` male piston-rod thread).
* ``QS-<G1/8|1/8|M5>-<od>`` straight, ``QSL-<thread>-<od>`` elbow,
  ``QST-<od>`` tee, ``QSS-<od>`` bulkhead push-in fittings (``1/8`` = R).

SMC (SMC catalogues; C96 / CP96 use the ISO 15552 interface):

* ``C96S<D?><B|L|F|G|C|D|T><bore>-<stroke>[C][...]`` and ``CP96S...``
  ISO 15552 cylinders (``D``: built-in magnet; mounting letter: B basic,
  L foot, F rod flange, G head flange, C single clevis, D double clevis,
  T centre trunnion);
* ``CJ2<B|L|F|D>[D]<6|10|16>-<stroke>[Z|...]`` CJ2 round cylinders
  (basic dimensions from the CJ2 catalogue, built on the round-cylinder
  geometry);
* ``KQ2<H|L|T|E><od>-<00|M5|01..04|G01..G04|N01..N04><suffix>`` KQ2
  push-in fittings (``01..04`` = R1/8..R1/2, ``G`` = G thread, ``N`` =
  NPT), e.g. ``KQ2H06-01AS``, ``KQ2L06-01AS``, ``KQ2T08-00A``.

Catalogue URLs (dimensions used, no CAD): :data:`CATALOGUES`.
"""

from __future__ import annotations

import re
from typing import Any, Dict

from .errors import PartNumberError

__all__ = ["CATALOGUES", "from_part_number", "parse_part_number"]

CATALOGUES: Dict[str, str] = {
    "Festo DSBC": "https://docs.rs-online.com/8476/A700000014456162.pdf",
    "Festo DSBG / ISO 15552 accessories": "https://docs.rs-online.com/c20a/A700000014064941.pdf",
    "Festo DSNU": "https://docs.rs-online.com/c894/A700000014065005.pdf",
    "Festo ADN": "https://cdn.shopify.com/s/files/1/0049/4855/7914/files/ADN_EN.pdf",
    "Festo QS": "https://www.ahlsell.fi/external-assets/Documents/54/38/AssetDocument77505438.pdf",
    "SMC KQ2": "https://ca01.smcworld.com/catalog/Clean-en/mpv/cat02-23-ft-kq2_en/data/cat02-23-ft-kq2_en.pdf",
    "SMC CJ2": "https://static.smc.eu/pdf/cj2.pdf",
    "SMC T / TU tubing": "https://static.smc.eu/pdf/T_EU.pdf",
    "SMC AC FRL": "https://docs.rs-online.com/8c24/A700000013416186.pdf",
}

_FESTO_CYL = re.compile(r"^(DSBC|DSNU|ADN)-(\d+)-(\d+)(?:-(.*))?$")
_QS = re.compile(r"^QS(L|T|S)?-(?:(G1/8|G1/4|G3/8|G1/2|1/8|1/4|3/8|1/2|M5)-)?(\d+)$")
_C96 = re.compile(r"^C(P)?96S(D)?([BLFGCDT])(\d+)-(\d+)(C)?(.*)$")
_CJ2 = re.compile(r"^C(D)?J2([BLFD])(\d+)-(\d+)([A-Z]*)(.*)$")
_KQ2 = re.compile(r"^KQ2([HLTE])(\d{2})-(00|M5|0[1-4]|G0[1-4]|N0[1-4])([A-Z]*)$")

_SMC_MOUNT = {"B": "basic", "L": "foot", "F": "rod flange", "G": "head flange", "C": "single clevis",
              "D": "double clevis", "T": "centre trunnion"}  # fmt: skip
_SIZE = {"01": "1/8", "02": "1/4", "03": "3/8", "04": "1/2"}


def parse_part_number(pn: str) -> Dict[str, Any]:
    """Configuration for a Festo / SMC part number (see module doc)."""
    text = str(pn).strip().upper().replace(" ", "")
    m = _FESTO_CYL.match(text)
    if m:
        series, bore, stroke, rest = (
            m.group(1),
            int(m.group(2)),
            int(m.group(3)),
            m.group(4) or "",
        )
        opts = [o for o in rest.split("-") if o]
        if series == "DSBC":
            if not opts or opts[0] not in ("P", "PPVA", "PPSA"):
                raise PartNumberError(
                    f"{pn}: DSBC-<bore>-<stroke>-<P|PPVA|PPSA>[-...] expected"
                )
            return _cfg(
                pn,
                "Festo",
                "ISO15552Cylinder",
                dict(bore=bore, stroke=stroke),
                opts,
                "Festo DSBC",
            )
        if series == "DSNU":
            if not opts or opts[0] not in ("P", "PPV", "PPS"):
                raise PartNumberError(
                    f"{pn}: DSNU-<bore>-<stroke>-<P|PPV|PPS>[-A] expected"
                )
            return _cfg(
                pn,
                "Festo",
                "RoundCylinder",
                dict(bore=bore, stroke=stroke),
                opts,
                "Festo DSNU",
            )
        if not opts or opts[0] not in ("I", "A"):
            raise PartNumberError(
                f"{pn}: ADN-<bore>-<stroke>-<I|A>-<P|PPS>[-A] expected"
            )
        rod = "female" if opts[0] == "I" else "male"
        return _cfg(
            pn,
            "Festo",
            "CompactCylinder",
            dict(bore=bore, stroke=stroke, rod_end=rod),
            opts[1:],
            "Festo ADN",
        )
    m = _QS.match(text)
    if m:
        kind = {None: "straight", "L": "elbow", "T": "tee", "S": "bulkhead"}[m.group(1)]
        thread, od = m.group(2), int(m.group(3))
        inputs: Dict[str, Any] = dict(kind=kind, tube_od=od)
        if kind in ("straight", "elbow"):
            if thread is None:
                raise PartNumberError(
                    f"{pn}: QS / QSL need a thread (QS-G1/8-6, QSL-1/8-6)"
                )
            if thread == "M5":
                raise PartNumberError(
                    f"{pn}: M5 push-in fittings are not in the KQ2 dimension table yet"
                )
            inputs["thread"] = thread if thread.startswith("G") else "R" + thread
        elif thread is not None:
            raise PartNumberError(f"{pn}: QST / QSS take no thread (QST-6, QSS-6)")
        return _cfg(
            pn,
            "Festo",
            "PushInFitting",
            inputs,
            [],
            "Festo QS",
            estimated="QS body dimensions from the SMC KQ2 table",
        )
    m = _C96.match(text)
    if m:
        bore, stroke = int(m.group(4)), int(m.group(5))
        opts = [
            o
            for o in [
                m.group(2) and "magnet",
                _SMC_MOUNT[m.group(3)],
                m.group(6) and "air cushion",
            ]
            if o
        ]
        name = "SMC CP96" if m.group(1) else "SMC C96"
        return _cfg(
            pn,
            "SMC",
            "ISO15552Cylinder",
            dict(bore=bore, stroke=stroke),
            opts,
            name,
            mounting=_SMC_MOUNT[m.group(3)],
        )
    m = _CJ2.match(text)
    if m:
        bore, stroke = int(m.group(3)), int(m.group(4))
        opts = [
            o
            for o in [
                m.group(1) and "magnet",
                _SMC_MOUNT.get(m.group(2)),
                m.group(5) or None,
            ]
            if o
        ]
        return _cfg(
            pn,
            "SMC",
            "RoundCylinder",
            dict(bore=bore, stroke=stroke, series="SMC CJ2"),
            opts,
            "SMC CJ2",
        )
    m = _KQ2.match(text)
    if m:
        kind = {"H": "straight", "L": "elbow", "T": "tee", "E": "bulkhead"}[m.group(1)]
        od, code = int(m.group(2)), m.group(3)
        inputs = dict(kind=kind, tube_od=od)
        if kind in ("straight", "elbow"):
            if code == "00":
                raise PartNumberError(
                    f"{pn}: KQ2H / KQ2L need a thread code (01..04, G01.., N01..)"
                )
            if code == "M5":
                raise PartNumberError(
                    f"{pn}: M5 push-in fittings are not in the KQ2 dimension table yet"
                )
            size = _SIZE[code[-2:]]
            inputs["thread"] = {"G": f"G{size}", "N": f"{size} NPT"}.get(
                code[0], f"R{size}"
            )
        elif code != "00":
            raise PartNumberError(f"{pn}: KQ2T / KQ2E unions use thread code 00")
        return _cfg(
            pn,
            "SMC",
            "PushInFitting",
            inputs,
            [m.group(4)] if m.group(4) else [],
            "SMC KQ2",
        )
    raise PartNumberError(
        f"unrecognised part number {pn!r}: expected Festo DSBC-32-100-PPVA-N3 / DSNU-16-50-PPV-A / "
        "ADN-32-25-I-P-A / QS-G1/8-6 / QSL-1/8-6 / QST-6, or SMC C96SDB32-100C / CP96SB50-200 / "
        "CJ2B16-50 / KQ2H06-01AS / KQ2L06-01AS / KQ2T08-00A"
    )


def _cfg(pn, vendor, item, inputs, options, catalogue, **extra):
    out = {"part_number": str(pn).strip(), "vendor": vendor, "item": item, "inputs": inputs,
           "options": options, "catalogue": CATALOGUES.get(catalogue, CATALOGUES["Festo DSBG / ISO 15552 accessories"] if "96" in catalogue else ""),
           "series": catalogue}  # fmt: skip
    out.update(extra)
    return out


def from_part_number(pn: str, **overrides: Any):
    """Build the configurable a vendor part number stands for; the part
    number lands on the BOM line (``part_number`` attribute)."""
    from . import cylinders, fittings

    cfg = parse_part_number(pn)
    cls = {
        "ISO15552Cylinder": cylinders.ISO15552Cylinder,
        "RoundCylinder": cylinders.RoundCylinder,
        "CompactCylinder": cylinders.CompactCylinder,
        "PushInFitting": fittings.PushInFitting,
    }[cfg["item"]]
    inputs = {**cfg["inputs"], **overrides}
    if cls is fittings.PushInFitting:
        obj = cls(**inputs, part_number=cfg["part_number"])
    else:
        obj = cls(**inputs)
        obj.part_number = cfg["part_number"]
    obj.vendor_config = cfg
    return obj
