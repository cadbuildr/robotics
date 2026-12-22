"""Hobby RC servos and serial-bus servos, modelled from published dimensions.

Servo frame (all servos, millimetres):

* body centred on X/Y, bottom of the case on ``z = 0``, top of the case at
  ``body_h``; +X runs along the case toward the output shaft (the output sits
  ``shaft_dx`` from the case centre);
* mounting ears (eared servos) from ``ear_z`` to ``ear_z + ear_t``, two
  holes ``ear_pitch`` apart on X;
* output boss then shaft on top; the shaft tip is the ``output`` anchor.

Anchors / interfaces:

``base`` (case bottom, +Z down); ``flange`` -> ``ServoFlange(frame)`` (ear
underside, +Z down, +X toward the output; the case bottom for bus servos);
``output`` -> ``ServoOutput(spline)`` (shaft tip, +Z up); ``ear_1`` /
``ear_2`` -> ``ScrewHole`` (group ``ears``, top of the ears, a stdlib screw
goes in); bus servos have ``mount_1..4`` anchors at their tapped bottom holes.

The dimensions are our own fit of public datasheets (case, ear span, hole
pitch, output offset) — good for brackets and clearances, not for injection
moulds. Every number is in :data:`SERVOS` / :data:`BUS_SERVOS`.
"""

from __future__ import annotations

import math
from typing import ClassVar, Dict, List, Tuple

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import ScrewHole
from cadbuildr.foundation.library import OneOf
from cadbuildr.robotics._library import part

from ._geom import box, cylinder_z, hole_z, polygon_z, rounded_box, spline_points
from .interfaces import ServoFlange, ServoOutput

__all__ = [
    "BUS_SERVOS",
    "BusServo",
    "HobbyServo",
    "SERVOS",
    "SPLINES",
    "PURCHASE",
    "ear_holes",
    "servo_bom",
    "servo_spec",
]

# Output splines: serrated shaft (``teeth`` on ``shaft_d`` major / ``root_d``
# minor), how deep the horn bore engages (= shaft height above the boss), the
# horn retaining screw (``screw``, tapped ``screw_depth`` into the shaft) and
# the horn hub. "21T" covers the SG90-class micro servos (4.8 mm, 21 teeth),
# "25T" the Futaba-compatible standard and STS servos (5.92 mm, 25 teeth).
# Estimated: root diameters (tooth depth), engagement depths, hub sizes.
SPLINES: Dict[str, Dict[str, float]] = {
    "21T": dict(
        teeth=21,
        shaft_d=4.8,
        root_d=4.4,
        shaft_h=3.0,
        hub_d=7.0,
        hub_h=4.0,
        screw="M2",
        screw_d=1.6,
        screw_depth=3.0,
    ),
    "25T": dict(
        teeth=25,
        shaft_d=5.92,
        root_d=5.5,
        shaft_h=3.8,
        hub_d=9.5,
        hub_h=5.5,
        screw="M3",
        screw_d=2.5,
        screw_depth=4.0,
    ),
}

# Eared RC servos. body_l x body_w x body_h case; ear_span tip to tip; holes
# ear_pitch apart (ear_hole_d); output shaft_dx from the case centre.
# Sources: manufacturer datasheets (Tower Pro SG90 / MG90S / MG996R, DSServo
# DS3218 drawings) for case, ear span, hole pitch, height and output offset.
# Standard servos have two holes per ear, ear_hole_dy (10 mm) apart across
# the case on the 49.5 mm pitch (MG996R / DS3218 drawings); micro servos one.
# Estimated: corner radii, gear-cover step, ear slot widths, the idler bump
# (idler_d / idler_dx / idler_h), boss heights, wire positions.
SERVOS: Dict[str, Dict] = {
    "SG90": dict(
        ear_hole_dy=0.0,
        corner_r=1.0,
        cover_step=0.4,
        ear_slot=1.2,
        idler_d=5.6,
        idler_dx=6.2,
        idler_h=1.6,
        frame="micro",
        spline="21T",
        body_l=22.8,
        body_w=12.2,
        body_h=22.7,
        ear_span=32.2,
        ear_pitch=27.8,
        ear_hole_d=2.0,
        ear_t=2.5,
        ear_z=15.9,
        boss_d=11.8,
        boss_h=4.0,
        shaft_dx=5.5,
        travel_deg=180,
        torque_kgcm=1.8,
        mass_g=9,
        screw="M2",
        color="#2f6fd6",
    ),
    "MG90S": dict(
        ear_hole_dy=0.0,
        corner_r=1.0,
        cover_step=0.4,
        ear_slot=1.2,
        idler_d=5.6,
        idler_dx=6.2,
        idler_h=1.6,
        frame="micro",
        spline="21T",
        body_l=22.8,
        body_w=12.2,
        body_h=22.5,
        ear_span=32.2,
        ear_pitch=27.8,
        ear_hole_d=2.0,
        ear_t=2.5,
        ear_z=15.9,
        boss_d=11.8,
        boss_h=4.0,
        shaft_dx=5.5,
        travel_deg=180,
        torque_kgcm=2.2,
        mass_g=13.4,
        screw="M2",
        color="#26262b",
    ),
    "MG996R": dict(
        ear_hole_dy=10.0,
        corner_r=1.5,
        cover_step=0.5,
        ear_slot=1.6,
        idler_d=8.0,
        idler_dx=10.5,
        idler_h=1.2,
        case_screws=True,
        frame="standard",
        spline="25T",
        body_l=40.7,
        body_w=19.7,
        body_h=37.0,
        ear_span=54.5,
        ear_pitch=49.5,
        ear_hole_d=4.2,
        ear_t=2.6,
        ear_z=26.7,
        boss_d=13.0,
        boss_h=3.2,
        shaft_dx=10.2,
        travel_deg=180,
        torque_kgcm=11.0,
        mass_g=55,
        screw="M3",
        color="#202024",
    ),
    "DS3218": dict(
        ear_hole_dy=10.0,
        corner_r=1.5,
        cover_step=0.5,
        ear_slot=0.0,
        idler_d=0.0,
        idler_dx=0.0,
        idler_h=0.0,
        case_screws=True,
        frame="standard",
        spline="25T",
        body_l=40.0,
        body_w=20.0,
        body_h=38.5,
        ear_span=54.5,
        ear_pitch=49.5,
        ear_hole_d=4.5,
        ear_t=2.5,
        ear_z=28.0,
        boss_d=14.0,
        boss_h=2.2,
        shaft_dx=10.0,
        travel_deg=270,
        torque_kgcm=20.0,
        mass_g=60,
        screw="M3",
        color="#1c1d21",
    ),
}

# Serial-bus servos (no ears: tapped holes in the case, horn on 25T).
BUS_SERVOS: Dict[str, Dict] = {
    "STS3215": dict(
        frame="sts3215",
        spline="25T",
        body_l=45.2,
        body_w=24.7,
        body_h=35.7,
        boss_d=20.0,
        boss_h=0.0,
        # the output sits in a 21 mm pocket: the drive horn (5.05 thick)
        # seats 3.1 below the top face and its face ends 1.95 above it
        output_z=32.6,
        output_pocket_d=21.0,
        # passive horn pocket in the bottom face (horn face 0.8 inside it)
        idler_pocket=(21.0, 0.8 + 3.1),
        # 4 x 2.0 mm case screws through the case, bottom to top (x, y)
        case_screws=((19.6, -10.0), (19.6, 10.0), (-20.2, -9.35), (-20.2, 9.35)),
        shaft_dx=12.5,
        mount_pitch_x=30.0,
        mount_pitch_y=17.0,
        mount_size="M2",
        travel_deg=360,
        torque_kgcm=19.5,
        mass_g=55,
        color="#141416",
    ),
}


# Where to buy each model (plain BomInfo mappings for cadbuildr-bom; USD,
# list price for one piece on 2026-12-09). STS3215: Feetech spec A/0
# (https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf):
# 45.23 x 24.73 case, 32 case height / 35 overall, 25T output, 55 +/- 1 g.
PURCHASE: Dict[str, Dict] = {
    "SG90": dict(
        part_number="SG90",
        designation="Micro servo 9 g, SG90 size (Adafruit 169 ships the TowerPro SG92R)",
        manufacturer="Tower Pro",
        vendor="Adafruit",
        sku="169",
        url="https://www.adafruit.com/product/169",
        unit_cost=5.95,
        mass_g=9.0,
    ),
    "STS3215": dict(
        part_number="STS3215-C001",
        designation="Feetech STS3215 serial bus servo, 7.4 V, 19.5 kg.cm, magnetic encoder",
        manufacturer="Feetech",
        vendor="Seeed Studio",
        sku="108090023",
        url="https://www.seeedstudio.com/STS3215-19kg-cm-7-4V-Serial-Servo-p-6338.html",
        unit_cost=20.00,
        mass_g=55.0,
        source="https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf",
    ),
}


def servo_bom(model: str) -> Dict:
    """BOM mapping (``cadbuildr.bom`` BomInfo contract) of a servo model:
    part number, vendor, price and mass when :data:`PURCHASE` lists it,
    else the model name and the table mass."""
    p = PURCHASE.get(model)
    if p is None:
        spec = servo_spec(model)
        return {
            "part_number": model,
            "designation": f"Servo {model}",
            "procurement": "buy",
            "category": "Servos",
            "mass_kg": spec["mass_g"] / 1000.0,
            "mass_source": "catalog",
        }
    vendor = {
        "vendor": p["vendor"],
        "sku": p.get("sku", p["part_number"]),
        "url": p["url"],
    }
    if p.get("unit_cost") is not None:
        vendor.update(unit_cost=p["unit_cost"], currency="USD")
    out = {
        "part_number": p["part_number"],
        "designation": p["designation"],
        "procurement": "buy",
        "category": "Servos",
        "mass_kg": p["mass_g"] / 1000.0,
        "mass_source": "catalog",
        "vendors": [vendor],
        "extra": {
            "manufacturer": p["manufacturer"],
            "price_checked": "2026-12-09",
            "sources": [p["source"]] if p.get("source") else [],
        },
    }
    if p.get("unit_cost") is not None:
        out.update(unit_cost=p["unit_cost"], currency="USD")
    return out


def ear_holes(spec: Dict) -> List[Tuple[float, float]]:
    """Ear hole centres (x, y) in the case frame, ``ear_1`` first: per ear
    side -X then +X, one hole (micro) or two ``ear_hole_dy`` apart (standard)."""
    if "ear_pitch" not in spec:
        return []
    p, dy = spec["ear_pitch"] / 2.0, spec.get("ear_hole_dy", 0.0)
    ys = (0.0,) if not dy else (-dy / 2.0, dy / 2.0)
    return [(sx * p, y) for sx in (-1.0, 1.0) for y in ys]


def servo_spec(model: str) -> Dict:
    """The table row of an eared or bus servo model (``KeyError`` listing the
    known models otherwise)."""
    if model in SERVOS:
        return SERVOS[model]
    if model in BUS_SERVOS:
        return BUS_SERVOS[model]
    raise KeyError(
        f"Unknown servo model {model!r}; known: {sorted(SERVOS) + sorted(BUS_SERVOS)}"
    )


class _ServoBase(Part):
    """Shared output (boss, shaft, anchors) and travel of every servo."""

    def _output(self, spec: Dict, model: str) -> None:
        spline = SPLINES[spec["spline"]]
        top = spec.get("output_z", spec["body_h"])
        dx = spec["shaft_dx"]
        if "output_pocket_d" in spec:  # horn pocket in the top of the case
            hole_z(self, dx, 0.0, spec["output_pocket_d"], top, spec["body_h"] + 0.01)
        boss_top = top + spec["boss_h"]
        if spec["boss_h"] > 0:
            cylinder_z(self, dx, 0.0, spec["boss_d"], top - 0.01, boss_top)
        # second gear bearing bump beside the output (SG90 / MG996R top cover)
        if spec.get("idler_d"):
            ix = dx - spec["idler_dx"]
            cylinder_z(
                self, ix, 0.0, spec["idler_d"], top - 0.01, top + spec["idler_h"]
            )
        shaft_top = boss_top + spline["shaft_h"]
        # serrated output spline, with the tapped hole of the horn screw
        polygon_z(
            self,
            spline_points(
                dx, 0.0, int(spline["teeth"]), spline["shaft_d"], spline["root_d"]
            ),
            boss_top - 0.01,
            shaft_top,
        )
        hole_z(
            self,
            dx,
            0.0,
            spline["screw_d"],
            shaft_top - spline["screw_depth"],
            shaft_top,
        )
        out = self.add_anchor(make_anchor("output", (dx, 0.0, shaft_top)))
        self.add_interface(ServoOutput(spline=spec["spline"], model=model), out)
        self.model = model
        self.spec = dict(spec)
        self.spline = spec["spline"]
        self.frame_size = spec["frame"]
        self.travel_deg = float(spec["travel_deg"])
        self.shaft_dx = float(dx)
        self.shaft_top = float(shaft_top)
        self.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True))

    def __bom__(self) -> Dict:
        return servo_bom(self.model)

    @property
    def half_travel_rad(self) -> float:
        """Half the travel, in radians (the joint goes +/- this from 0)."""
        return math.radians(self.travel_deg / 2.0)

    def horn_face_height(self) -> float:
        """Height of a horn's top face above the case bottom (a horn of this
        servo's spline seated on the shaft)."""
        spline = SPLINES[self.spline]
        return self.shaft_top - spline["shaft_h"] + spline["hub_h"]


@part(
    category="Servos",
    name="Hobby servo",
    description="RC hobby servo (SG90, MG90S, MG996R, DS3218) with ear screw holes and a revolute output.",
)
class HobbyServo(_ServoBase):
    """RC hobby servo: three-piece case (bottom cover, middle case, inset
    gear cover), slotted mounting ears, output boss with the second-gear
    bump, serrated output spline with the tapped horn-screw hole, case
    screws (standard size) and the 3-wire lead.

    Estimated: see the ``SERVOS`` comment (radii, cover step, slots, bump,
    wire layout); case, ears, hole pitch, height and output offset are from
    the datasheets.

    Args:
        model: servo model (case, ears, output spline and travel from ``SERVOS``).
    """

    TABLE: ClassVar[Dict] = SERVOS

    def __init__(self, model: OneOf[SERVOS] = "SG90"):
        if model not in self.TABLE:
            raise KeyError(
                f"Unknown hobby servo {model!r}; known: {sorted(self.TABLE)}"
                + (" (STS3215 is a BusServo)" if model in BUS_SERVOS else "")
            )
        spec = self.TABLE[model]
        L, W, H = spec["body_l"], spec["body_w"], spec["body_h"]
        ez, et = spec["ear_z"], spec["ear_t"]
        r = spec["corner_r"]
        # three-piece case: bottom cover, middle case, gear cover (the gear
        # cover sits on the ears and is inset by the cover step)
        st = spec["cover_step"]
        rounded_box(self, 0.0, 0.0, L, W, r, 0.0, ez + et)
        rounded_box(
            self, 0.0, 0.0, L - 2 * st, W - 2 * st, max(r - st, 0.3), ez + et - 0.01, H
        )
        # mounting ears: holes, and the slot from each hole to the ear tip
        rounded_box(self, 0.0, 0.0, spec["ear_span"], W, 1.0, ez, ez + et)
        hd = spec["ear_hole_d"]
        for hx, hy in ear_holes(spec):
            hole_z(self, hx, hy, hd, ez, ez + et)
            if spec.get("ear_slot"):
                sx = 1.0 if hx > 0 else -1.0
                x0 = hx
                x1 = sx * (spec["ear_span"] / 2.0 + 0.5)
                box(
                    self,
                    (x0 + x1) / 2.0,
                    hy,
                    abs(x1 - x0),
                    spec["ear_slot"],
                    ez - 0.01,
                    ez + et + 0.01,
                    cut=True,
                )
        # bottom-cover screws (standard servos: four corner screws)
        if spec.get("case_screws"):
            sx, sy = L / 2.0 - 3.0, W / 2.0 - 2.5
            for x in (-sx, sx):
                for y in (-sy, sy):
                    hole_z(self, x, y, 2.4, 0.0, 2.5)
        # cable: strain-relief block and three 26 AWG wires (1.0 mm insulated)
        box(self, -L / 2.0 - 1.0, 0.0, 2.0, 3.6, 1.5, 5.0)
        for y in (-1.0, 0.0, 1.0):
            cylinder_z(self, y, 3.25, 1.0, -L / 2.0 - 12.0, -L / 2.0 - 1.99, plane="yz")
        self._output(spec, model)
        self.paint(spec["color"])

        flange = self.add_anchor(make_anchor("flange", (0.0, 0.0, ez), z_down=True))
        self.add_interface(ServoFlange(frame=spec["frame"], model=model), flange)
        for i, (x, y) in enumerate(ear_holes(spec), start=1):
            ear = self.add_anchor(make_anchor(f"ear_{i}", (x, y, ez + et)))
            self.add_interface(
                ScrewHole(size=spec["screw"], depth=et, drilled=True), ear, group="ears"
            )


@part(
    category="Servos",
    name="Bus servo",
    description="Serial-bus servo (Feetech STS3215) with tapped case holes and a 360 deg output.",
)
class BusServo(_ServoBase):
    """Serial-bus smart servo (daisy-chained, position feedback), no ears.

    Source: Feetech STS3215 spec A/0 drawing (45.23 x 24.73 case, 32 case
    height / 35 overall, 25T output, 55 g; checked 2026-12-09 against
    https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf).
    Measured on the Feetech case meshes shipped with Open Duck Mini v2
    (apirrone/Open_Duck_Mini, robots/open_duck_mini_v2, commit b23317a,
    2026-12-09): case 45.22 x 24.72 x 35.7 (bottom 14.1 / middle 13.9 /
    top 9.7); output axis 12.5 mm from the case centre (10.11 from the
    output end), in a pocket so a seated ``FeetechHorn("drive")`` face is
    1.95 above the top face (z = 37.65); the passive horn sits in a bottom
    pocket, its face 0.8 inside the bottom face; four 2.0 mm case screws
    through the full case height at (19.6, +/-10.0) and (-20.2, +/-9.35)
    (``case_screw_<n>`` on the top face, ``case_screw_bottom_<n>`` on the
    bottom face, +Z out of the case; self-tapping M2 engages the 2.0 mm bore,
    so a bracket screw on either face needs only a clear plate hole).
    Estimated: the M2 hole pattern (30 x 17), connector positions, pocket
    diameters (21 mm).

    Anchors besides the output: ``bus_1`` / ``bus_2`` (the two 3-pin bus
    sockets, +Z out of the mouth, kind ``feetech-3p`` for cables) and
    ``idler`` (bottom of the passive hub on the output axis, +Z down, where
    a ``FeetechHorn("idler")`` seats).

    Args:
        model: bus servo model (case, tapped holes, output from ``BUS_SERVOS``).
    """

    TABLE: ClassVar[Dict] = BUS_SERVOS

    def __init__(self, model: OneOf[BUS_SERVOS] = "STS3215"):
        if model not in self.TABLE:
            raise KeyError(f"Unknown bus servo {model!r}; known: {sorted(self.TABLE)}")
        spec = self.TABLE[model]
        L, W, H = spec["body_l"], spec["body_w"], spec["body_h"]
        rounded_box(self, 0.0, 0.0, L, W, 2.0, 0.0, H)
        # Passive idler horn pocket in the bottom face, under the output.
        pocket_d, pocket_h = spec["idler_pocket"]
        hole_z(self, spec["shaft_dx"], 0.0, pocket_d, -0.01, pocket_h)
        # Case screws run through the whole case (bottom cover to top cover);
        # a bracket clamping either face reuses them with a longer screw
        # (self-tapping M2 into the 2.0 mm bore).
        for k, (x, y) in enumerate(spec["case_screws"], start=1):
            hole_z(self, x, y, 2.0, -0.01, H + 0.01)
            self.add_anchor(make_anchor(f"case_screw_{k}", (x, y, H)))
            self.add_anchor(
                make_anchor(f"case_screw_bottom_{k}", (x, y, 0.0), z_down=True)
            )
        # Two connector sockets recessed in the end away from the output
        # (nothing stands proud of the case: brackets clamp the case faces).
        for k, y in enumerate((-5.0, 5.0), start=1):
            box(self, -L / 2.0 + 0.79, y, 1.6, 7.0, H - 10.0, H - 4.0, cut=True)
            self.add_anchor(
                make_anchor(
                    f"bus_{k}",
                    (-L / 2.0, y, H - 7.0),
                    z_axis=(-1.0, 0.0, 0.0),
                    x_axis=(0.0, 1.0, 0.0),
                )
            )
        self.add_anchor(
            make_anchor("idler", (spec["shaft_dx"], 0.0, pocket_h), z_down=True)
        )
        self._output(spec, model)
        self.paint(spec["color"])

        flange = self.add_anchor(make_anchor("flange", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(ServoFlange(frame=spec["frame"], model=model), flange)
        px, py = spec["mount_pitch_x"] / 2.0, spec["mount_pitch_y"] / 2.0
        k = 0
        for x in (-px, px):
            for y in (-py, py):
                k += 1
                hole_z(self, x, y, 1.6, 0.0, 4.0)
                # Tapped holes: the screw comes up through the bracket, so the
                # ScrewHole lives on the bracket (see ServoMountPlate); here
                # only the anchor.
                self.add_anchor(make_anchor(f"mount_{k}", (x, y, 0.0), z_down=True))
