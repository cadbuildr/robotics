"""``Coilover``: a coil-over rear shock with a ``travel`` pose, sized from the
published standards.

* **Sizes.** The full SRAM / RockShox metric grid: eyelet 190 / 210 / 230 /
  250 eye-to-eye and trunnion 165 / 185 / 205 / 225, each with four strokes
  in 2.5 mm steps [D1]; a trunnion shock is 25 mm shorter than the eyelet
  shock of the same stroke [D4][D6]. Imperial sizes 6.5 x 1.5 .. 8.75 x
  2.75 [D3](S)[D5][D7][D8].
* **Eye.** The shock eyelet is **12.7 mm wide** with a **15 mm** bushing
  bore [D7][D9](S). The frame clevis gap is the *reducer (hardware) width*,
  15-40 mm or more, a frame property [D6][D10][D11](S): ``hardware_width``
  is an input and the reducers are drawn either side of the eye.
* **Spring.** Chosen by **rate x stroke label** like a real coil: the brand
  sets the inner diameter and the free length for the stroke label
  (``SPRING_BRANDS``), the label must exceed the shock stroke [D8], and the
  wire is solved with the stdlib EN 13906-1 formulas (largest wire whose
  integer coils give the rate and still clear solid). The spring OD must
  stay inside SRAM's 60 mm envelope [D1].
* **Sag.** ``sag(rider_kg, leverage_ratio)`` and ``Coilover.rate_for`` use
  the Fox calculator inputs: rider weight x 60 % rear bias x leverage ratio
  / spring rate [D17]; target 25-30 % [D16][D17].

Frame: shock axis Z, the lower (body) mount centre at the origin with its
bolt along X; the upper (shaft) eye at ``eye_to_eye - travel``.
``eye_lower`` / ``eye_upper`` (``Bore`` of the bolt, along X) take the
mounting bolts; ``eye_lower_face`` (``PlaneFace``, -X) is the outer face of
the lower reducer, the face that sits against a frame clevis tab.
"""

from __future__ import annotations

from typing import ClassVar, Optional

from cadbuildr.foundation import Assembly, Circle, Extrusion, Part, Point, make_anchor
from cadbuildr.foundation.interfaces import Bore
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly
from cadbuildr.stdlib.springs._design import (
    SPRING_WIRES,
    compression_rate,
    solid_length,
)
from cadbuildr.stdlib.springs.compression_spring_part import (
    DEAD_COILS,
    END_PITCH,
    CompressionSpring,
)

from ._geom import disc, face, sketch_at, tube
from .kinematics import MechanismError


class ShockError(MechanismError):
    """A shock that cannot be built: unknown size, spring outside the
    envelope, no wire for the rate, a value with no public figure."""


def _grid() -> dict:
    out = {}
    for e, t, s0 in (
        (190, 165, 37.5),
        (210, 185, 47.5),
        (230, 205, 57.5),
        (250, 225, 67.5),
    ):
        for k in range(4):
            s = s0 + 2.5 * k
            out[f"{e}x{s:g}"] = dict(
                eye=float(e), stroke=s, mount="eyelet", src=("D1",)
            )
            out[f"{t}x{s:g} trunnion"] = dict(
                eye=float(t), stroke=s, mount="trunnion", src=("D1", "D4", "D6")
            )
    return out


# eye-to-eye, stroke (mm), mount, sources.
SHOCK_SIZES: dict = _grid()
SHOCK_SIZES.update(
    {
        '6.5x1.5"': dict(eye=165.0, stroke=38.0, mount="eyelet", src=("D3(S)",)),
        '7.5x2.0"': dict(eye=190.5, stroke=50.8, mount="eyelet", src=("D8",)),
        '7.875x2.25"': dict(eye=200.0, stroke=57.0, mount="eyelet", src=("D5", "D7")),
        '8.5x2.5"': dict(eye=216.0, stroke=63.0, mount="eyelet", src=("D7", "D8")),
        '8.75x2.75"': dict(eye=222.0, stroke=68.0, mount="eyelet", src=("D3(S)", "D8")),
    }
)
TRUNNION_OFFSET = 25.0  # trunnion = eyelet - 25 at the same stroke [D4][D6]

EYE_WIDTH = 12.7  # shock eyelet width [D7]
EYE_BORE = 15.0  # eyelet bore = bushing OD [D7][D9](S)
BOLTS = (6.0, 8.0, 10.0)  # mounting bolt diameters [D5][D6][D7]
# Reducer (hardware) width: a frame property, metric 15-40 in 5 mm steps,
# overall 15 to ~70; 22.2 x 8 is one named kit [D6][D10][D11](S).
HARDWARE_WIDTH = 22.2
HARDWARE_RANGE = (15.0, 70.0)
EYE_OD = 22.0  # eyelet outer diameter: illustrative (not in the sources)
TRUNNION_BOLT = None  # trunnion bolt thread / width: unknown (frame-specific [D10])
BODY_OD = 40.0  # damper body (illustrative)
SHAFT_D = 12.7  # damper shaft (illustrative)
SPRING_ENVELOPE_OD = 60.0  # max spring OD through full travel [D1]
LBIN_TO_NMM = 0.17513  # 1 lb/in in N/mm (derived; [D18](S))
REAR_BIAS = 0.6  # Fox calculator rear weight bias [D17]
SAG_TARGET = (0.25, 0.30)  # of stroke [D16][D17]
# Spring brands: inner diameter and free length by stroke label (mm).
# Sprindex ID 38.3, 126 (55) / 142 (65) / 160 (75) [D14](S); Fox ID 1.385 in
# = 35.2 [D8] (its free length depends on the rate: pass free_length);
# RockShox 151 (57.5-65) / 174 (67.5-75) [D13](S), ID unknown.
SPRING_BRANDS: dict = {
    "Sprindex": dict(
        id=38.3, lengths={55.0: 126.0, 65.0: 142.0, 75.0: 160.0}, src=("D14(S)",)
    ),
    "Fox": dict(id=35.2, lengths=None, src=("D8",)),
    "RockShox": dict(id=None, lengths={65.0: 151.0, 75.0: 174.0}, src=("D13(S)",)),
}
PRELOAD = 2.0  # mm: ~1 mm per collar turn, max 2 turns [D17]
COLLAR = 12.0  # spring collar height below the upper eye (illustrative)
# shaft kept inside the body at top-out: seal head + bushing + piston
SHAFT_GUIDE = 40.0
# shaft end above the lower eye when bottomed (piston never reaches the eye)
SHAFT_END_CLEARANCE = 5.0

# dark anodised grey: light enough that the viewer shades its curvature
# (near-black "#24272c" rendered as a flat silhouette)
DAMPER_BLACK = "#666c75"
SHAFT_CHROME = "#d8dde3"
SPRING_ORANGE = "#e06a1b"
REDUCER_ALU = "#b9bec6"


def spring_label(brand: str, stroke: float) -> tuple:
    """(stroke label, free length) of the shortest ``brand`` spring whose
    label exceeds ``stroke`` [D8]."""
    row = SPRING_BRANDS[brand]
    if row["lengths"] is None:
        raise ShockError(
            f"{brand} spring free lengths depend on the rate (map §5.4): "
            "pass free_length=<the spring's printed free length>"
        )
    for label, L in sorted(row["lengths"].items()):
        if label >= stroke:
            return label, L
    raise ShockError(f"no {brand} spring label covers a {stroke:g} mm stroke")


def solve_wire(
    rate: float, inner_d: float, free_length: float, stroke: float, wire="EN 10270-2"
) -> dict:
    """The largest wire (0.05 mm steps) whose integer active coils give
    ``rate`` (N/mm) within half a 25 lb/in step and still leave ``stroke``
    of travel to solid (EN 13906-1 rate and solid-length formulas)."""
    G = SPRING_WIRES[wire].G
    tol = 0.5 * 25.0 * LBIN_TO_NMM
    best = None
    for i in range(int(4.0 / 0.05), int(12.0 / 0.05) + 1):
        d = round(i * 0.05, 2)
        D = inner_d + d
        n = round(G * d**4 / (8.0 * D**3 * rate))
        if n < 3:
            continue
        r = compression_rate(G, d, D, n)
        if abs(r - rate) > tol:
            continue
        # travel to solid (EN 13906-1), and the stdlib's swept-solid minimum
        # length (coils never touch) at full compression
        if free_length - solid_length(d, n + 2, "ground") < stroke:
            continue
        if free_length - stroke <= (2 * DEAD_COILS + n) * END_PITCH * d + 0.5:
            continue
        best = dict(d=d, D=D, n=n, rate=r, od=inner_d + 2 * d, wire=wire)
    if best is None:
        raise ShockError(
            f"no wire gives {rate / LBIN_TO_NMM:.0f} lb/in on a {inner_d:g} ID x "
            f"{free_length:g} spring with {stroke:g} mm to solid"
        )
    return best


class _Eye:
    @staticmethod
    def add(part: Part, z: float, name: str, bolt: float) -> None:
        """A 12.7 mm eyelet across X at height ``z``, bored for the 15 mm
        bushing; the bushing (bolt bore) is drawn in the reducers."""
        tube(
            part,
            (-EYE_WIDTH / 2, 0, z),
            (EYE_WIDTH / 2, 0, z),
            EYE_OD,
            wall=(EYE_OD - EYE_BORE) / 2,
        )


def _reducers(width: float, bolt: float, name: str) -> Part:
    """Two reducers (hardware) either side of a 12.7 eye: a bushing through
    the 15 mm bore plus a collar out to ``width`` [D6][D10]."""
    r = Part()
    r.name.value = name  # type: ignore[attr-defined]
    # solid bushing + collars, then one bolt bore through all of them (two
    # coincident bore cuts do not render)
    tube(r, (-width / 2, 0, 0), (width / 2, 0, 0), EYE_BORE)
    for s in (-1.0, 1.0):
        tube(r, (s * EYE_WIDTH / 2, 0, 0), (s * width / 2, 0, 0), EYE_OD - 2.0)
    sk = sketch_at(r, (-width / 2 - 1.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    r.add_operation(
        Extrusion(Circle(Point(sk, 0.0, 0.0), bolt / 2), width + 2.0, cut=True)
    )
    r.paint(REDUCER_ALU)
    face(r, "centre", (0, 0, 0), z_axis=(0.0, 0.0, -1.0))
    return r


@assembly(
    category="Suspension",
    name="Coilover shock",
    standard="Metric / trunnion / imperial rear shock (SRAM grid), 12.7 x 15 eyelets, spring by rate x stroke",
    configurations={
        "210x50, top-out": dict(),
        "210x50, bottomed": dict(travel=50.0),
        "230x60, 30 % sag": dict(size="230x60", travel=18.0),
        "185x55 trunnion": dict(size="185x55 trunnion"),
    },
)
class Coilover(Assembly):
    """Damper body (grounded, lower mount), shaft + upper eye (moved by the
    ``travel`` pose), reducers either side of each eyelet, spring perch on
    the body and collar on the shaft, and a stdlib ``CompressionSpring``.

    Args:
        size: ``SHOCK_SIZES`` key ("210x50", "185x50 trunnion", '8.5x2.5"').
        travel: shaft travel from full extension (the pose), 0..stroke.
        hardware_width: reducer width = the frame clevis gap (frame property).
        bolt: mounting bolt diameter (6 / 8 / 10).
        spring_rate: spring rate label, lb/in (25 lb/in steps [D16]).
        brand: ``SPRING_BRANDS`` key (sets ID and free length).
        free_length: spring free length, required for brands whose length
            depends on the rate (Fox).
    """

    SIZES: ClassVar[dict] = SHOCK_SIZES

    def __init__(
        self,
        size: OneOf[SHOCK_SIZES] = "210x50",
        travel: Num(min=0, max=75, step=0.5) = 0.0,
        hardware_width: Num(min=15, max=70, step=0.1) = HARDWARE_WIDTH,
        bolt: Num(min=6, max=10, step=2) = 8.0,
        spring_rate: Num(min=150, max=700, step=25) = 450.0,
        brand: str = "Sprindex",  # a SPRING_BRANDS key (Fox needs free_length)
        free_length: Optional[float] = None,
    ):
        super().__init__()
        if size not in SHOCK_SIZES:
            raise ShockError(f"unknown shock size {size!r}; pick {list(SHOCK_SIZES)}")
        row = SHOCK_SIZES[size]
        E, S = row["eye"], row["stroke"]
        t = float(travel)
        if not 0.0 <= t <= S:
            raise ShockError(f"travel {t} mm outside the {size} stroke 0..{S:g}")
        hw, b = float(hardware_width), float(bolt)
        if float(bolt) not in BOLTS:
            raise ShockError(f"bolt {bolt:g} mm; shock bolts are {BOLTS}")
        if not HARDWARE_RANGE[0] <= hw <= HARDWARE_RANGE[1]:
            raise ShockError(
                f"hardware width {hw:g} outside {HARDWARE_RANGE} [D6][D10]"
            )
        if hw < EYE_WIDTH:
            raise ShockError(f"hardware {hw:g} narrower than the {EYE_WIDTH} eye")
        self.size, self.travel, self.stroke, self.mount = size, t, S, row["mount"]
        self.hardware_width, self.bolt = hw, b
        eye_h = E - t
        body_top = E - S - 12.0  # seal a stroke + bumper below the upper eye at top-out

        # spring: brand ID + free length by stroke label, wire solved for the rate
        if brand not in SPRING_BRANDS:
            raise ShockError(
                f"unknown spring brand {brand!r}; pick {list(SPRING_BRANDS)}"
            )
        brow = SPRING_BRANDS[brand]
        inner_d = brow["id"]
        if inner_d is None:
            raise ShockError(
                f"the {brand} spring ID is unknown (map §5.4); use Sprindex or Fox"
            )
        if free_length is None:
            label, L0 = spring_label(brand, S)
        else:
            label, L0 = None, float(free_length)
        rate_target = float(spring_rate) * LBIN_TO_NMM
        sw = solve_wire(rate_target, inner_d, L0, S + PRELOAD)
        if sw["od"] > SPRING_ENVELOPE_OD:
            raise ShockError(
                f"spring OD {sw['od']:.1f} mm exceeds the {SPRING_ENVELOPE_OD:g} mm envelope [D1]"
            )
        perch_z = (E - EYE_OD / 2 - COLLAR) - (L0 - PRELOAD)
        if perch_z < EYE_OD / 2 + 4.0:
            raise ShockError(
                f"a {L0:g} mm spring does not fit a {E:g} mm shock (perch at {perch_z:.0f})"
            )

        body = Part()
        body.name.value = "damper_body"  # type: ignore[attr-defined]
        if row["mount"] == "eyelet":
            _Eye.add(body, 0.0, "eye_lower", b)
        else:  # trunnion: a block with side bosses; its bolts are frame-specific
            disc(body, -EYE_OD / 2, EYE_OD / 2, BODY_OD / 2 + 4.0)
            tube(body, (-BODY_OD / 2 - 10.0, 0, 0), (BODY_OD / 2 + 10.0, 0, 0), 14.0)
        disc(body, EYE_OD / 2 - 2.0, body_top, BODY_OD / 2)
        perch_r = inner_d / 2 + sw["d"] + 3.0
        disc(body, perch_z - 6.0, perch_z, perch_r)  # spring perch
        body.paint(DAMPER_BLACK)
        face(body, "perch", (0.0, 0.0, perch_z))
        face(body, "eye_lower_centre", (0.0, 0.0, 0.0), z_axis=(0.0, 0.0, 1.0))
        lower_face = face(
            body,
            "eye_lower_face",
            (-hw / 2, 0.0, 0.0),
            z_axis=(-1.0, 0.0, 0.0),
            x_axis=(0.0, 0.0, 1.0),
        )
        face(body, "shaft_seat", (0.0, 0.0, eye_h))
        if row["mount"] == "eyelet":
            body.add_interface(
                Bore(d=b),
                body.add_anchor(
                    make_anchor(
                        "eye_lower", (-hw / 2, 0.0, 0.0), z_axis=(1.0, 0.0, 0.0)
                    )
                ),
            )
        self.ground(body)
        if row["mount"] == "eyelet":
            red_l = _reducers(hw, b, "reducers_lower")
            self.connect(
                red_l.interface("centre"),
                body.interface("eye_lower_centre"),
                name="reducers_lower",
            )

        shaft = Part()
        shaft.name.value = "shaft"  # type: ignore[attr-defined]
        _Eye.add(shaft, 0.0, "eye_upper", b)
        shaft_end = E - (EYE_OD / 2 + S + SHAFT_END_CLEARANCE)  # below the upper eye
        tube(shaft, (0, 0, -EYE_OD / 2 + 1.0), (0, 0, -shaft_end), SHAFT_D)
        # the collar overlaps the eye by 1 mm (a tangent contact does not render)
        disc(shaft, -EYE_OD / 2 - COLLAR, -EYE_OD / 2 + 1.0, perch_r)
        shaft.paint(SHAFT_CHROME)
        face(shaft, "eye", (0.0, 0.0, 0.0), z_axis=(0.0, 0.0, -1.0))
        face(shaft, "eye_centre", (0.0, 0.0, 0.0), z_axis=(0.0, 0.0, 1.0))
        shaft.add_interface(
            Bore(d=b),
            shaft.add_anchor(
                make_anchor("eye_upper", (-hw / 2, 0.0, 0.0), z_axis=(1.0, 0.0, 0.0))
            ),
        )
        self.connect(shaft.interface("eye"), body.interface("shaft_seat"), name="shaft")
        red_u = _reducers(hw, b, "reducers_upper")
        self.connect(
            red_u.interface("centre"),
            shaft.interface("eye_centre"),
            name="reducers_upper",
        )

        installed = (eye_h - EYE_OD / 2 - COLLAR) - perch_z
        spring = CompressionSpring(
            wire_diameter=sw["d"],
            mean_diameter=sw["D"],
            free_length=round(installed, 2),
            active_coils=sw["n"],
            wire=sw["wire"],
            stroke=0.0,
        )
        # a spring of another length is another part: give it its own name
        spring.name.value = f"coil_spring_{installed:.0f}mm"  # type: ignore[attr-defined]
        self.connect(spring.interface("bottom"), body.interface("perch"), name="spring")
        if row["mount"] == "eyelet":
            self.expose(body.interface("eye_lower"), "eye_lower")
        self.expose(lower_face, "eye_lower_face")
        self.expose(shaft.interface("eye_upper"), "eye_upper")
        self.spring_rate = sw["rate"]  # N/mm, of the solved spring
        self.spring_rate_lbin = sw["rate"] / LBIN_TO_NMM
        self.spring_spec = dict(sw, label=label, free_length=L0, brand=brand)
        self.spring_od = sw["od"]
        self.spring_free_length, self.spring_length = L0, installed
        self.spring_force = self.spring_rate * (L0 - installed)
        self.eye_to_eye = eye_h
        self.shaft_end_z = eye_h - shaft_end  # in the body frame
        self.shaft_in_body = body_top - self.shaft_end_z
        if self.shaft_in_body < SHAFT_GUIDE - 1e-6:
            raise ShockError(
                f"{size}: only {self.shaft_in_body:.0f} mm of shaft stays in the body "
                f"at this pose, under SHAFT_GUIDE ({SHAFT_GUIDE:g} mm)"
            )
        self.body, self.shaft, self.spring = body, shaft, spring

    def sag(
        self, rider_kg: float, leverage_ratio: float, rear_bias: float = REAR_BIAS
    ) -> float:
        """Static sag as a fraction of stroke: rider weight x rear bias x
        leverage ratio / spring rate (Fox calculator inputs [D17]); compare
        with ``SAG_TARGET`` 25-30 % [D16][D17]."""
        f = float(rider_kg) * 9.81 * float(rear_bias) * float(leverage_ratio)
        return (f / self.spring_rate - PRELOAD) / self.stroke

    @staticmethod
    def rate_for(
        rider_kg: float,
        leverage_ratio: float,
        stroke: float,
        sag: float = 0.25,
        rear_bias: float = REAR_BIAS,
    ) -> float:
        """Spring rate (lb/in, rounded to the 25 lb/in step [D16]) for a
        ``sag`` fraction of ``stroke`` [D17]."""
        f = float(rider_kg) * 9.81 * float(rear_bias) * float(leverage_ratio)
        r = f / (float(sag) * float(stroke) + PRELOAD) / LBIN_TO_NMM
        return 25.0 * round(r / 25.0)


__all__ = [
    "Coilover",
    "EYE_BORE",
    "EYE_WIDTH",
    "HARDWARE_WIDTH",
    "SHOCK_SIZES",
    "SPRING_BRANDS",
    "ShockError",
    "solve_wire",
]
