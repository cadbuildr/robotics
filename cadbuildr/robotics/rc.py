"""RC radio gear for small models: receivers and NiMH receiver packs.

Receiver frame: case centred on X/Y with its bottom on ``z = 0``; the servo
pin header is on the -X end (pins along -X), the two antenna leads leave
the +X end. Pack frame: cells along X, bottom of the wrap on ``z = 0``,
the lead (with its servo plug) leaves the -X end (``folded``: it turns up
and lies back along the top). ``front_x`` is the pack's foremost x.

Anchors: ``base`` (bottom, +Z down, PlaneFace: sit it on a tray or the
floor of a fuselage), ``top`` (+Z up); the receiver adds ``ch_<k>`` (pin
tips of channel ``k``), the pack ``plug`` (end of its lead).

Sources (the dimension rows below cite them):

* [R1] FrSky Archer R4 retail spec (UnmannedTechShop, FR listing):
  30 x 17 x 6.2 mm, 3.8 g, 3.5-10 V.
* [R2] FrSky Archer R6 retail spec (HorusRC): 33 x 15 x 9.7 mm, 3.5 g.
* [R3] IEC 60086-2 R03 (AAA) envelope, max diameter 10.5 mm, max height
  44.5 mm: the ``PRIMARY["AAA"]`` row of ``cadbuildr.batteries``.

Estimated (``_EST``): header position and pin length (the listings give the
envelope only), antenna lead length, NiMH cell mass, wrap thickness.
"""

from __future__ import annotations

from typing import ClassVar, Dict

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import box, cylinder_z, rounded_box

__all__ = ["RC_RECEIVERS", "RECEIVER_PACKS", "RCReceiver", "ReceiverPack"]

#: Servo header pitch (0.1 in) and the standard 0.64 mm square pin.
PIN_PITCH = 2.54
PIN_SIZE = 0.64
#: Pin length beyond the header block, mm (estimate: not in [R1]/[R2]).
PIN_LENGTH_EST = 6.0
#: Antenna lead (coax) diameter and drawn length, mm (estimate).
ANTENNA_D_EST, ANTENNA_LEN_EST = 1.1, 60.0
#: NiMH AAA cell mass, g (estimate: no datasheet in the sources).
NIMH_AAA_MASS_EST = 12.0
#: Heat-shrink wrap thickness, mm (estimate).
WRAP_EST = 0.3
#: Servo-plug body length, mm, and how far a folded lead leaves the pack
#: end before it turns up (estimates).
PLUG_LENGTH = 14.0
LEAD_BEND_EST = 2.5

RC_RECEIVERS: Dict[str, Dict] = {
    # body_l x body_w x body_h, mass from the cited listing; channels = PWM outputs
    "Archer R4": dict(
        body_l=30.0, body_w=17.0, body_h=6.2, mass_g=3.8, channels=4, src="R1"
    ),
    "Archer R6": dict(
        body_l=33.0, body_w=15.0, body_h=9.7, mass_g=3.5, channels=6, src="R2"
    ),
}

#: cells x layout -> voltage; AAA cells [R3]
RECEIVER_PACKS: Dict[str, Dict] = {
    "4xAAA 2x2": dict(cells=4, rows=2, cell_d=10.5, cell_l=44.5, volts=4.8, src="R3"),
    "4xAAA flat": dict(cells=4, rows=1, cell_d=10.5, cell_l=44.5, volts=4.8, src="R3"),
}

CASE_BLACK = "#1d1f22"
PIN_GOLD = "#d4a72c"
ANTENNA = "#2a2a2a"
WRAP_BLUE = "#2d63c8"
LEAD = ("#8a4b2a", "#c0392b", "#e8c547")  # brown / red / orange-yellow (JR)


def _faces(p: Part, h: float) -> None:
    p.add_interface(
        PlaneFace(name="base"),
        p.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True)),
    )
    p.add_interface(
        PlaneFace(name="top"), p.add_anchor(make_anchor("top", (0.0, 0.0, h)))
    )


@part(
    category="RC",
    name="RC receiver",
    description="Small RC receiver (FrSky Archer R4 / R6 envelope) with its servo pin header and two antenna leads.",
)
class RCReceiver(Part):
    """Shrink-wrapped receiver case with the servo pin header (3 rows:
    signal / + / -, one column per channel) on the -X end and two antenna
    leads out of the +X end. Case and mass from the cited listing; header
    and antenna layout estimated.

    Args:
        model: receiver (``RC_RECEIVERS``).
    """

    TABLE: ClassVar[Dict] = RC_RECEIVERS

    def __init__(self, model: OneOf[RC_RECEIVERS] = "Archer R4"):
        s = self.TABLE[model]
        L, W, H = s["body_l"], s["body_w"], s["body_h"]
        rounded_box(self, 0.0, 0.0, L, W, 1.5, 0.0, H)
        n = int(s["channels"])
        # header block (black) inset in the -X end, pins out along -X
        span = n * PIN_PITCH
        hx0 = -L / 2.0
        zc = [H / 2.0 + (i - 1) * PIN_PITCH * 0.7 for i in range(3)]
        for k in range(n):
            y = -span / 2.0 + PIN_PITCH * (k + 0.5)
            for z in zc:
                box(
                    self,
                    y,
                    z,
                    PIN_SIZE,
                    PIN_SIZE,
                    hx0 - PIN_LENGTH_EST,
                    hx0 + 0.1,
                    plane="yz",
                )
            self.add_anchor(
                make_anchor(
                    f"ch_{k + 1}",
                    (hx0 - PIN_LENGTH_EST, y, zc[0]),
                    z_axis=(-1.0, 0.0, 0.0),
                )
            )
        # two antenna leads from the +X end, splayed in Y
        for y in (-W / 4.0, W / 4.0):
            cylinder_z(
                self,
                y,
                H / 2.0,
                ANTENNA_D_EST,
                L / 2.0 - 0.1,
                L / 2.0 + ANTENNA_LEN_EST,
                plane="yz",
            )
        _faces(self, H)
        self.model, self.mass_g, self.channels = model, s["mass_g"], n
        self.length, self.width, self.height = L, W, H
        self.paint(CASE_BLACK)


@part(
    category="RC",
    name="NiMH receiver pack",
    description="4.8 V NiMH receiver pack: four AAA cells (IEC R03 envelope) in heat-shrink, with a servo-plug lead.",
)
class ReceiverPack(Part):
    """Four AAA cells [R3] side by side (``flat``) or 2 x 2 (``2x2``) in a
    heat-shrink wrap, the lead with a 3-pin servo plug out of the -X end.
    Cell mass estimated (``NIMH_AAA_MASS_EST``).

    Args:
        layout: pack layout (``RECEIVER_PACKS``).
        lead_length: lead length to the plug.
        folded: the lead turns up at the -X end and runs back along the top,
            the plug lying on the pack (how it is packed into a fuselage
            nose); off, it sticks straight out of the -X end.
    """

    TABLE: ClassVar[Dict] = RECEIVER_PACKS

    def __init__(
        self,
        layout: OneOf[RECEIVER_PACKS] = "4xAAA 2x2",
        lead_length: Num(min=10, max=300, step=1, unit="mm") = 40.0,
        folded: bool = False,
    ):
        s = self.TABLE[layout]
        d, Lc, rows = s["cell_d"], s["cell_l"], int(s["rows"])
        cols = int(s["cells"]) // rows
        W = cols * d + 2 * WRAP_EST
        H = rows * d + 2 * WRAP_EST
        L = Lc + 2 * WRAP_EST
        # wrap: rounded box, the cell ends show as shallow rings
        rounded_box(self, 0.0, 0.0, L, W, 0.5, 0.0, H, plane="xy")
        for c in range(cols):
            y = -W / 2.0 + WRAP_EST + d * (c + 0.5)
            for r in range(rows):
                z = WRAP_EST + d * (r + 0.5)
                for x0, x1 in (
                    (-L / 2.0 - 0.4, -L / 2.0 + 0.01),
                    (L / 2.0 - 0.01, L / 2.0 + 0.4),
                ):
                    cylinder_z(self, y, z, d * 0.8, x0, x1, plane="yz")
        if folded:
            # out of the -X end, up the end face, back along the top; the
            # plug lies on the top, pointing +X
            xf = -L / 2.0 - LEAD_BEND_EST
            zt = H + 0.45
            run = min(
                max(float(lead_length) - LEAD_BEND_EST - (zt - H / 2.0), 3.0),
                L - PLUG_LENGTH - 1.0,
            )
            for y in (-1.0, 0.0, 1.0):
                cylinder_z(self, y, H / 2.0, 0.9, xf, -L / 2.0, plane="yz")
                cylinder_z(self, xf, y, 0.9, H / 2.0 - 0.45, zt + 0.45)
                cylinder_z(self, y, zt, 0.9, xf - 0.45, xf + run, plane="yz")
            x0 = xf + run
            box(self, 0.0, H + 2.0, 7.6, 4.0, x0, x0 + PLUG_LENGTH, plane="yz")
            self.add_anchor(
                make_anchor(
                    "plug", (x0 + PLUG_LENGTH, 0.0, H + 2.0), z_axis=(1.0, 0.0, 0.0)
                )
            )
            self.front_x = xf - 0.45
        else:
            # lead: three wires out of the -X end, then the plug
            x_end = -L / 2.0 - float(lead_length)
            for y in (-1.0, 0.0, 1.0):
                cylinder_z(
                    self, y, H / 2.0, 0.9, x_end + PLUG_LENGTH, -L / 2.0, plane="yz"
                )
            box(self, 0.0, H / 2.0, 7.6, 4.0, x_end, x_end + PLUG_LENGTH, plane="yz")
            self.add_anchor(
                make_anchor("plug", (x_end, 0.0, H / 2.0), z_axis=(-1.0, 0.0, 0.0))
            )
            self.front_x = x_end
        _faces(self, H)
        self.layout, self.volts = layout, s["volts"]
        self.mass_g = int(s["cells"]) * NIMH_AAA_MASS_EST
        self.length, self.width, self.height = L, W, H
        self.paint(WRAP_BLUE)
