"""Air preparation: modular filter / regulator / lubricator (FRL) units.

Modules are keep-out envelopes (named ``...Envelope``: bowls, diaphragm,
knob and gauge are outlines, not mechanisms) with the real connections:
threaded IN / OUT ports on the port axis (``PortThread``), the modular
side faces (``ModuleIn`` / ``ModuleOut``) that butt two modules together,
and the regulator's gauge port. :class:`ModularSpacer` is the clamp that
joins two modules; :class:`FRLUnit` is filter + regulator + lubricator.

SMC AC20 / AC30 / AC40 catalogue (sources in :mod:`.tables`): ports P1
(Rc standard, G / NPT options), gauge port P2, overall length A of the
F.R.L. unit, B (port axis to the bowl bottom), C (port axis to the top),
module width F, maintenance clearance G, unit mass. Estimated: module
depth = F, body block 0.45 F below / 0.5 F above the port axis, bowl
diameter 0.8 F, regulator bonnet 0.55 F, spacer clamp F + 3 x 6 mm.
"""

from __future__ import annotations

from typing import ClassVar, Literal

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.library import OneOf
from cadbuildr.robotics._library import assembly, part

from ._common import bom, pick
from ._geom import COLOURS, PneumaticPart, anchor_at, named
from .interfaces import ModuleIn, ModuleOut, PortThread
from .tables import AC_FRL
from .threads import thread_spec

__all__ = ["FRLModuleEnvelope", "FRLUnit", "MODULES", "ModularSpacer"]

MODULES = ("filter", "regulator", "lubricator", "filter-regulator")


def _port(series: str, size: str, thread_type: str) -> str:
    s = AC_FRL[series]
    if size not in s["P1"]:
        from .errors import unknown

        raise unknown(f"{series} port size", size, s["P1"])
    if thread_type == "NPT":
        return f"{size} NPT"
    if thread_type not in ("Rc", "G"):
        raise ValueError(f"FRL thread_type must be Rc, G or NPT, got {thread_type!r}")
    return f"{thread_type}{size}"


@part(
    category="Pneumatics/Air preparation",
    name="FRL module envelope",
    standard="SMC AC modular series (keep-out)",
    description="Keep-out envelope of one modular filter, regulator, lubricator or filter-regulator with its threaded IN / OUT ports and modular side faces.",
    configurations={
        "AC20 filter 1/4": dict(series="AC20", module="filter", port="1/4"),
        "AC30 regulator 3/8": dict(series="AC30", module="regulator", port="3/8"),
    },
)
class FRLModuleEnvelope(PneumaticPart):
    """FRL module. Frame: port axis along X through the origin (flow toward
    +X), +Z up. Anchors: ``in`` / ``out`` (modular faces), ``port_in`` /
    ``port_out`` (``PortThread``), regulator ``gauge`` (P2).

    Args:
        series: AC20, AC30, AC40.
        module: filter, regulator, lubricator, filter-regulator.
        port: port size (series dependent: 1/8 1/4 | 1/4 3/8 | 1/4 3/8 1/2).
        thread_type: Rc (standard), G or NPT.
    """

    MATERIAL: ClassVar[str] = "aluminium"

    def __init__(
        self,
        series: OneOf[AC_FRL] = "AC20",
        module: Literal[
            "filter", "regulator", "lubricator", "filter-regulator"
        ] = "filter",
        port: str = "1/4",
        thread_type: Literal["Rc", "G", "NPT"] = "Rc",
    ):
        s = pick(AC_FRL, series, "FRL series")
        if module not in MODULES:
            from .errors import unknown

            raise unknown("FRL module", module, MODULES)
        thread = _port(series, str(port), thread_type)
        self._init_tracking()
        F = s["F"]
        g = (s["A"] - 3 * F) / 2
        self.box(-F / 2, F / 2, -F / 2, F / 2, -0.45 * F, 0.5 * F)
        if module in ("filter", "lubricator", "filter-regulator"):
            self.disc(0.4 * F, -s["B"] + 0.05 * s["B"], -0.45 * F)
            self.disc(0.12 * F, -s["B"], -s["B"] + 0.05 * s["B"])  # drain
        if module in ("regulator", "filter-regulator"):
            self.disc(0.275 * F, 0.5 * F, s["C"])
            gauge = anchor_at(
                self, "gauge", (0, F / 2, 0), z_axis=(0, 1, 0), x_axis=(1, 0, 0)
            )
            self.add_interface(
                PortThread(
                    thread=f"Rc{s['P2']}" if thread_type != "NPT" else f"{s['P2']} NPT",
                    name="gauge",
                ),
                gauge,
            )
        spec = thread_spec(thread)
        for name, x, nx in (("port_in", -F / 2, -1), ("port_out", F / 2, 1)):
            a = anchor_at(self, name, (x, 0, 0), z_axis=(nx, 0, 0), x_axis=(0, 0, 1))
            self.threaded_port(a, thread, depth=min(spec.port_depth(), 0.3 * F))
            self.add_interface(
                PortThread(thread=thread, name="IN" if nx < 0 else "OUT"), a
            )
        i = anchor_at(
            self, "in", (-F / 2 - g / 2, 0, 0), z_axis=(-1, 0, 0), x_axis=(0, 0, 1)
        )
        self.add_interface(ModuleIn(series=series), i)
        o = anchor_at(
            self, "out", (F / 2 + g / 2, 0, 0), z_axis=(1, 0, 0), x_axis=(0, 0, 1)
        )
        self.add_interface(ModuleOut(series=series), o)
        self.series, self.module, self.thread, self.width = series, module, thread, F
        self.maintenance_clearance = s["G"]
        self.paint(COLOURS["envelope"])

    def __bom__(self):
        return bom(
            self,
            designation=f"{self.series} {self.module} {self.thread}",
            category="Pneumatics/Air preparation",
            mass_kg=None,
            procurement="buy",
        )


@part(
    category="Pneumatics/Air preparation",
    name="Modular spacer",
    description="Clamp band joining two modular FRL units at their side faces.",
    configurations={"AC20": dict(series="AC20")},
)
class ModularSpacer(PneumaticPart):
    """Spacer clamp. Frame: joint plane on x = 0 (``seat``: +Z = +X, onto
    the upstream module's ``out``).

    Args:
        series: AC20, AC30, AC40.
    """

    MATERIAL: ClassVar[str] = "zinc die-cast"

    def __init__(self, series: OneOf[AC_FRL] = "AC20"):
        s = pick(AC_FRL, series, "FRL series")
        self._init_tracking()
        F, w, t = s["F"], 6.0, 1.5
        for y0, y1 in ((-F / 2 - t, -F / 2), (F / 2, F / 2 + t)):
            self.box(-w / 2, w / 2, y0, y1, -0.35 * F, 0.45 * F)
        self.box(-w / 2, w / 2, -F / 2 - t, F / 2 + t, 0.45 * F, 0.45 * F + t)
        seat = anchor_at(self, "seat", (0, 0, 0), z_axis=(-1, 0, 0), x_axis=(0, 0, 1))
        self.add_interface(ModuleIn(series=series), seat)
        self.series = series
        self.paint(COLOURS["black"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Modular spacer for {self.series}",
            category="Pneumatics/Air preparation",
        )


@assembly(
    category="Pneumatics/Air preparation",
    name="FRL unit",
    standard="SMC AC modular series",
    description="Filter + regulator + lubricator joined by modular spacers, IN / OUT ports exposed.",
    configurations={
        "AC20 1/4": dict(series="AC20", port="1/4"),
        "AC40 1/2": dict(series="AC40", port="1/2"),
    },
)
class FRLUnit(Assembly):
    """Modular FRL. The filter is grounded with its port axis on X; the
    regulator and lubricator follow along +X. Interfaces: ``port_in``
    (filter IN), ``port_out`` (lubricator OUT), ``gauge``.

    Args:
        series: AC20, AC30, AC40.
        port: port size.
        thread_type: Rc, G or NPT.
    """

    def __init__(
        self,
        series: OneOf[AC_FRL] = "AC20",
        port: str = "1/4",
        thread_type: Literal["Rc", "G", "NPT"] = "Rc",
    ):
        mods = [named(FRLModuleEnvelope(series=series, module=m, port=port, thread_type=thread_type), m)
                for m in ("filter", "regulator", "lubricator")]  # fmt: skip
        self.ground(mods[0])
        self.spacers = []
        for k, (a, b) in enumerate(zip(mods, mods[1:])):
            self.connect(b.interface("in"), a.interface("out"))
            sp = named(ModularSpacer(series=series), f"spacer_{k + 1}")
            self.connect(sp.interface("seat"), a.interface("out"))
            self.spacers.append(sp)
        self.expose(mods[0].interface("port_in"), as_="port_in")
        self.expose(mods[-1].interface("port_out"), as_="port_out")
        self.expose(mods[1].interface("gauge"), as_="gauge")
        s = AC_FRL[series]
        self.series, self.modules, self.overall_length, self.mass_catalogue_kg = (
            series,
            mods,
            s["A"],
            s["mass"],
        )
        self.part_number = f"{series}-{'F' if thread_type == 'G' else 'N' if thread_type == 'NPT' else ''}{ {'1/8': '01', '1/4': '02', '3/8': '03', '1/2': '04'}[port] }"

    def __bom__(self):
        return {
            "designation": f"F.R.L. unit {self.series}",
            "part_number": self.part_number,
            "explode": False,
            "procurement": "buy",
            "mass_kg": self.mass_catalogue_kg,
            "mass_source": "catalog",
            "vendors": [{"vendor": "SMC", "sku": self.part_number}],
            "category": "Pneumatics/Air preparation",
        }
