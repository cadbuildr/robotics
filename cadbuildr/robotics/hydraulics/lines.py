"""Lines: EN 10305-4 tube (straight and bent along a route) and SAE J517 /
EN 853 / EN 857 hose assemblies with crimp fittings.

Routes are polylines in mm; every corner becomes a circular arc of the
bend radius tangent to both legs, so the tube or hose is one hollow solid
of straight extrusions and revolved arcs (real ID and OD) with a
:class:`~.interfaces.TubeEnd` / :class:`~.interfaces.HoseEnd` at both ends.

``__checks__`` on :class:`BentTube` and :class:`HoseAssembly`:

* ``hydraulics.bend_radius`` (error): a bend tighter than the minimum
  (tube: 2.5 OD, estimated die radius; hose: the standard's minimum bend
  radius);
* ``hydraulics.pressure_rating``: the line's rating (tube: DIN 2413
  Barlow; hose: the standard's working pressure) >= ``system_pressure_bar``
  x ``safety``;
* ``hydraulics.velocity``: mean velocity at ``flow_lpm`` against the limit
  of the ``line`` type (suction / return / pressure).
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, List, Optional, Sequence, Tuple

from cadbuildr.foundation import (
    Assembly,
    Axis,
    Circle,
    Extrusion,
    Lathe,
    Line,
    Point,
    Sketch,
    anchor_plane,
)
from cadbuildr.foundation.checks import issue
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._geom import (
    COLOURS,
    HydraulicPart,
    bom,
    cross,
    dot,
    named,
    norm,
    unit,
    v_add,
    v_mul,
    v_sub,
)
from .calc import pressure_issue, tube_rating, velocity_issue
from .errors import RoutingError, TubeSizeMismatch, unknown
from .fittings import TubeNut, _sleeve_dims, end_dims
from .interfaces import FittingEnd, HoseEnd, HoseSocket, TubeEnd
from .tables import (
    ESTIMATED_HOSE,
    HOSE_STANDARD,
    HOSES,
    TUBE_GRADES,
    TUBE_MIN_BEND_FACTOR,
    TUBE_SIZES,
)

__all__ = [
    "BentTube",
    "Hose",
    "HoseAssembly",
    "HoseFitting",
    "HoseStem",
    "HydraulicTube",
    "hose_spec",
    "plan_route",
    "tube_spec",
]

Vec = Tuple[float, float, float]


def tube_spec(od: Any, wall: Any, grade: str = "E235") -> Dict[str, float]:
    """EN 10305-4 tube: OD, wall, ID, rating (bar)."""
    try:
        od_f, wall_f = float(od), float(wall)
    except (TypeError, ValueError):
        raise unknown(
            "tube size",
            f"{od}x{wall}",
            [f"{o}x{w}" for o, ws in TUBE_SIZES.items() for w in ws],
        ) from None
    if od_f not in TUBE_SIZES or wall_f not in TUBE_SIZES[od_f]:
        raise unknown("EN 10305-4 tube", f"{od_f:g}x{wall_f:g}",
                      [f"{o:g}x{w:g}" for o, ws in TUBE_SIZES.items() for w in ws])  # fmt: skip
    if grade not in TUBE_GRADES:
        raise unknown("tube grade", grade, TUBE_GRADES)
    return {"od": od_f, "wall": wall_f, "id": od_f - 2 * wall_f,
            "pressure_bar": tube_rating(od_f, wall_f, grade), "grade": grade}  # fmt: skip


def hose_spec(hose: str, dash: Any) -> Dict[str, Any]:
    key = (
        str(hose)
        .upper()
        .replace(" ", "")
        .replace("100", "")
        .replace("EN853", "")
        .replace("EN857", "")
    )
    if key not in HOSES:
        raise unknown("hose type", hose, HOSES)
    try:
        d = int(str(dash).replace("-", ""))
    except ValueError:
        raise unknown(f"{key} dash size", dash, [f"-{k}" for k in HOSES[key]]) from None
    if d not in HOSES[key]:
        raise unknown(f"{key} dash size", dash, [f"-{k}" for k in HOSES[key]])
    i_d, o_d, wp, mbr = HOSES[key][d]
    return {"hose": key, "dash": d, "id": i_d, "od": o_d, "pressure_bar": wp,
            "min_bend_radius": mbr, "standard": HOSE_STANDARD[key]}  # fmt: skip


# --------------------------------------------------------------------------- #
# Route planning
# --------------------------------------------------------------------------- #


def plan_route(
    points: Sequence[Sequence[float]], radius: float
) -> List[Dict[str, Any]]:
    """Split a polyline into straight and arc segments (arc radius
    ``radius`` tangent to both legs). Raises :class:`~.errors.RoutingError`
    for zero-length legs, reversals or legs too short for their bends."""
    pts = [tuple(float(c) for c in p) for p in points]
    if len(pts) < 2:
        raise RoutingError("a route needs at least two points")
    dirs = []
    for a, b in zip(pts, pts[1:]):
        L = norm(v_sub(b, a))
        if L < 1e-6:
            raise RoutingError(f"zero-length leg at {a}")
        dirs.append(unit(v_sub(b, a)))
    tangents = [0.0] * len(pts)
    bends = {}
    for i in range(1, len(pts) - 1):
        d1, d2 = dirs[i - 1], dirs[i]
        c = max(-1.0, min(1.0, dot(d1, d2)))
        phi = math.acos(c)
        if phi < 1e-6:
            continue
        if phi > math.radians(179):
            raise RoutingError(f"route reverses at point {i} {pts[i]}")
        t = radius * math.tan(phi / 2)
        tangents[i] = t
        bends[i] = phi
    segs: List[Dict[str, Any]] = []
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        L = norm(v_sub(b, a))
        free = L - tangents[i] - tangents[i + 1]
        if free < -1e-6:
            raise RoutingError(
                f"leg {i} ({L:.1f} mm) is shorter than its bends need "
                f"({tangents[i] + tangents[i + 1]:.1f} mm at R{radius:g}): lengthen it or reduce the radius"
            )
        start = v_add(a, v_mul(dirs[i], tangents[i]))
        if free > 1e-6:
            segs.append(
                {"kind": "line", "start": start, "dir": dirs[i], "length": free}
            )
        if (i + 1) in bends:
            phi = bends[i + 1]
            d1, d2 = dirs[i], dirs[i + 1]
            p0 = v_add(start, v_mul(d1, max(free, 0.0)))
            n = unit(v_sub(d2, v_mul(d1, dot(d1, d2))))  # toward the centre
            segs.append({"kind": "arc", "start": p0, "dir": d1, "normal": n, "radius": radius,
                         "angle": phi})  # fmt: skip
    return segs


class _Routed(HydraulicPart):
    """A hollow round section swept along a planned route."""

    def _sweep(self, segs, r_out: float, r_in: float) -> Tuple[Vec, Vec, Vec, Vec]:
        length = 0.0
        for s in segs:
            if s["kind"] == "line":
                self.tube(r_out, r_in, 0.0, s["length"], pos=s["start"], axis=s["dir"])
                length += s["length"]
            else:
                R, phi = s["radius"], s["angle"]
                anc = self._hidden(s["start"], s["dir"], s["normal"])
                for r, cut in ((r_out, False), (r_in, True)):
                    if r <= 0:
                        continue
                    sk = Sketch(anchor_plane(anc))
                    axis = Axis(Line(Point(sk, R, 0.0), Point(sk, R, 1.0)))
                    self.add_operation(
                        Lathe(
                            Circle(sk.origin, r), axis, cut=cut, angle=math.degrees(phi)
                        )
                    )
                v = math.pi * (r_out**2 - r_in**2) * R * phi
                self._track(v)
                length += R * phi
        first, last = segs[0], segs[-1]
        p_a, d_a = first["start"], first["dir"]
        if last["kind"] == "line":
            p_b = v_add(last["start"], v_mul(last["dir"], last["length"]))
            d_b = last["dir"]
        else:
            R, phi, d, n = last["radius"], last["angle"], last["dir"], last["normal"]
            c = v_add(last["start"], v_mul(n, R))
            p_b = v_add(
                c, v_add(v_mul(n, -R * math.cos(phi)), v_mul(d, R * math.sin(phi)))
            )
            d_b = unit(v_add(v_mul(d, math.cos(phi)), v_mul(n, math.sin(phi))))
        self.developed_length = round(length, 2)
        return p_a, d_a, p_b, d_b


# --------------------------------------------------------------------------- #
# Tube
# --------------------------------------------------------------------------- #


_TUBE_ODS = [int(o) for o in TUBE_SIZES]


@part(
    category="Hydraulics/Tube",
    name="Hydraulic tube (straight)",
    standard="EN 10305-4 (E235 / E355), DIN 2413 Barlow rating",
    description="Seamless cold-drawn precision steel tube: real OD and ID, TubeEnd at both ends, rated pressure by the Barlow formula.",
    configurations={
        "12x1.5 x 500": dict(od=12, wall=1.5, length=500),
        "20x2 x 1000": dict(od=20, wall=2.0, length=1000),
        "38x5 E355 x 300": dict(od=38, wall=5.0, length=300, grade="E355"),
    },
)
class HydraulicTube(_Routed):
    """Straight tube along +Z from ``a`` (z = 0, +Z out = -Z) to ``b``
    (z = length). ``pressure_bar`` = DIN 2413 static Barlow rating.

    Args:
        od: outside diameter (EN 10305-4 sizes 6 .. 42).
        wall: wall thickness (the sizes listed per OD in tables.TUBE_SIZES).
        length: cut length.
        grade: E235 or E355 (+N).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(
        self,
        od: OneOf[_TUBE_ODS] = 12,
        wall: Num(min=0.5, max=6, step=0.5) = 1.5,
        length: Num(min=10, max=6000, step=1) = 500,
        grade: OneOf[list(TUBE_GRADES)] = "E235",
    ):
        self._init_tracking()
        t = tube_spec(od, wall, grade)
        self.tube(t["od"] / 2, t["id"] / 2, 0.0, float(length))
        self.add_interface(
            TubeEnd(od=t["od"], wall=t["wall"], grade=grade),
            self.anchor_at("a", (0, 0, 0), (0, 0, -1), (1, 0, 0)),
        )
        self.add_interface(
            TubeEnd(od=t["od"], wall=t["wall"], grade=grade),
            self.anchor_at("b", (0, 0, float(length)), (0, 0, 1), (1, 0, 0)),
        )
        self.spec, self.length, self.developed_length = t, float(length), float(length)
        self.pressure_bar = t["pressure_bar"]
        self.paint(COLOURS["steel"])

    def __bom__(self):
        t = self.spec
        return bom(self, designation=f"Tube EN 10305-4 {t['od']:g}x{t['wall']:g} {t['grade']}+N",
                   unit="m", quantity=round(self.length / 1000.0, 3), procurement="stock",
                   category="Hydraulics/Tube")  # fmt: skip


@part(
    category="Hydraulics/Tube",
    name="Bent tube (routed)",
    standard="EN 10305-4, DIN 2413",
    description="One bent tube along a polyline: straight legs and bends of the bend radius tangent to both legs, real ID / OD; checks bend radius, pressure rating and flow velocity.",
    configurations={
        "12x1.5 L-bend": dict(
            od=12, wall=1.5, points=[(0, 0, 0), (0, 0, 200), (150, 0, 200)]
        ),
        "20x2 offset": dict(
            od=20,
            wall=2.0,
            points=[(0, 0, 0), (0, 0, 150), (100, 0, 250), (100, 0, 400)],
        ),
        "15x2 3D": dict(
            od=15,
            wall=2.0,
            points=[(0, 0, 0), (0, 0, 120), (0, 160, 120), (140, 160, 120)],
        ),
    },
    example={"od": 12, "wall": 1.5, "points": [(0, 0, 0), (0, 0, 200), (150, 0, 200)]},
)
class BentTube(_Routed):
    """A bent tube (frame: the route's coordinates). ``a`` at the first
    point (+Z out of the tube, back along the first leg), ``b`` at the last.

    Estimated: default bend radius 2.5 x OD (usual steel-tube bending die).

    Args:
        od: outside diameter.
        wall: wall thickness.
        points: route polyline (mm); corners become bends.
        bend_radius: centre-line bend radius (default 2.5 OD).
        grade: E235 or E355.
        system_pressure_bar: system pressure for the rating check.
        safety: factor on the system pressure for the rating check.
        flow_lpm: flow for the velocity check.
        line: suction, return or pressure (velocity limit).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(
        self,
        od: OneOf[_TUBE_ODS] = 12,
        wall: Num(min=0.5, max=6, step=0.5) = 1.5,
        points: List[Tuple[float, float, float]] = (
            (0, 0, 0),
            (0, 0, 200),
            (150, 0, 200),
        ),
        bend_radius: Optional[float] = None,
        grade: OneOf[list(TUBE_GRADES)] = "E235",
        system_pressure_bar: Optional[float] = None,
        safety: Num(min=1, max=4, step=0.05) = 1.0,
        flow_lpm: Optional[float] = None,
        line: OneOf[["pressure", "return", "suction"]] = "pressure",
        a_x: Optional[Tuple[float, float, float]] = None,
    ):
        self._init_tracking()
        t = tube_spec(od, wall, grade)
        R = (
            float(bend_radius)
            if bend_radius is not None
            else TUBE_MIN_BEND_FACTOR * t["od"]
        )
        if R <= t["od"] / 2:
            raise RoutingError(f"bend radius {R:g} <= tube radius {t['od'] / 2:g}")
        self.segments = plan_route(points, R)
        p_a, d_a, p_b, d_b = self._sweep(self.segments, t["od"] / 2, t["id"] / 2)
        self.add_interface(
            TubeEnd(od=t["od"], wall=t["wall"], grade=grade),
            self.anchor_at("a", p_a, v_mul(d_a, -1), a_x),
        )
        self.add_interface(
            TubeEnd(od=t["od"], wall=t["wall"], grade=grade),
            self.anchor_at("b", p_b, d_b),
        )
        self.spec, self.bend_radius, self.pressure_bar = t, R, t["pressure_bar"]
        self.min_bend_radius = TUBE_MIN_BEND_FACTOR * t["od"]
        self.system_pressure_bar, self.safety = system_pressure_bar, float(safety)
        self.flow_lpm, self.line = flow_lpm, line
        self.bends = [
            round(math.degrees(s["angle"]), 2)
            for s in self.segments
            if s["kind"] == "arc"
        ]
        self.estimated = ["bend radius 2.5 x OD default"]
        self.paint(COLOURS["steel"])

    def __checks__(self):
        out = []
        name = self.name.value
        if self.bends and self.bend_radius < self.min_bend_radius - 1e-9:
            out.append(issue("error", "hydraulics.bend_radius",
                             f"tube {self.spec['od']:g} mm bent on R{self.bend_radius:g} < minimum R{self.min_bend_radius:g}",
                             components=[name], delta={"radius": self.bend_radius, "min": self.min_bend_radius},
                             fix=f"bend on R >= {self.min_bend_radius:g} mm or use an elbow fitting"))  # fmt: skip
        for f in (
            pressure_issue(self.pressure_bar, self.system_pressure_bar, self.safety,
                           f"tube {self.spec['od']:g}x{self.spec['wall']:g} {self.spec['grade']}", components=[name]),
            velocity_issue(self.flow_lpm, self.spec["id"], self.line, components=[name]),
        ):  # fmt: skip
            if f:
                out.append(f)
        return out

    def __bom__(self):
        t = self.spec
        return bom(self, designation=f"Bent tube EN 10305-4 {t['od']:g}x{t['wall']:g} {t['grade']}+N, "
                   f"{len(self.bends)} bends R{self.bend_radius:g}",
                   unit="m", quantity=round(self.developed_length / 1000.0, 3), procurement="make",
                   category="Hydraulics/Tube")  # fmt: skip


# --------------------------------------------------------------------------- #
# Hose
# --------------------------------------------------------------------------- #


_HOSE_TYPES = list(HOSES)


@part(
    category="Hydraulics/Hose",
    name="Hydraulic hose (routed)",
    standard="EN 853 / EN 857 / SAE J517",
    description="Hose body along a polyline with bends of the given radius: real ID / OD, HoseEnd at both ends.",
    configurations={
        "2SN -8 U": dict(
            hose="2SN",
            dash=8,
            points=[(0, 0, 0), (0, 0, 250), (400, 0, 250), (400, 0, 0)],
            bend_radius=180,
        ),
        "R12 -12 straight": dict(hose="R12", dash=12, points=[(0, 0, 0), (0, 0, 600)]),
    },
)
class Hose(_Routed):
    """Hose body (frame: the route's coordinates); ``a`` / ``b`` HoseEnds.

    Args:
        hose: 1SN, 2SN (EN 853), 2SC (EN 857), R1AT, R2AT, R12 (SAE J517).
        dash: dash size (-4 .. -32 by type).
        points: route polyline (mm).
        bend_radius: centre-line bend radius (default: the minimum bend radius).
        a_x: x axis of end ``a``.
    """

    MATERIAL: ClassVar[str] = "hose"

    def __init__(
        self,
        hose: OneOf[_HOSE_TYPES] = "2SN",
        dash: int = 8,
        points: List[Tuple[float, float, float]] = ((0, 0, 0), (0, 0, 400)),
        bend_radius: Optional[float] = None,
        a_x: Optional[Tuple[float, float, float]] = None,
    ):
        self._init_tracking()
        h = hose_spec(hose, dash)
        R = (
            float(bend_radius)
            if bend_radius is not None
            else float(h["min_bend_radius"])
        )
        self.segments = plan_route(points, R)
        p_a, d_a, p_b, d_b = self._sweep(self.segments, h["od"] / 2, h["id"] / 2)
        self.add_interface(
            HoseEnd(hose=h["hose"], dash=h["dash"]),
            self.anchor_at("a", p_a, v_mul(d_a, -1), a_x),
        )
        self.add_interface(
            HoseEnd(hose=h["hose"], dash=h["dash"]), self.anchor_at("b", p_b, d_b)
        )
        self.spec, self.bend_radius = h, R
        self.bends = [
            round(math.degrees(s["angle"]), 2)
            for s in self.segments
            if s["kind"] == "arc"
        ]
        self.estimated = [ESTIMATED_HOSE]
        self.paint(COLOURS["hose"])

    def __bom__(self):
        h = self.spec
        return bom(self, designation=f"Hose {h['standard']} -{h['dash']} (DN{h['id']:g})",
                   unit="m", quantity=round(self.developed_length / 1000.0, 3), procurement="stock",
                   category="Hydraulics/Hose")  # fmt: skip


@part(
    category="Hydraulics/Hose",
    name="Hose crimp stem (with ferrule)",
    standard="ISO 12151-2 (24 deg DKOL) / ISO 12151-1 (ORFS) / ISO 12151-5 (JIC) form",
    description="Crimped hose stem and ferrule: the system's female sealing nose (24 deg cone, ORFS flat face or 37 deg seat), shank through the swivel nut, ferrule with the hose socket and the insert.",
    configurations={
        "2SN -8, 24 deg L12": dict(hose="2SN", dash=8, system="24DEG", size="L12"),
        "R12 -12, ORFS -12": dict(hose="R12", dash=12, system="ORFS", size="-12"),
        "R2AT -8, JIC -8": dict(hose="R2AT", dash=8, system="JIC", size="-8"),
    },
)
class HoseStem(HydraulicPart):
    """Hose stem + ferrule (frame: origin on the sealing plane, +Z away from
    the body, like :class:`~.fittings.TubeNut`). Interfaces: ``body``
    (female :class:`~.interfaces.FittingEnd`, exposed by the hose fitting),
    ``swivel`` (where its nut seats), ``hose`` (:class:`~.interfaces.HoseSocket`).

    Estimated: 24 degree nose = the body cone over 0.8 of its depth (the
    DKO O-ring on the nose is not modelled), ferrule 2.2 x hose OD long and
    hose OD + 4 mm, insert wall 1 mm, collar lengths.

    Args:
        hose: hose type.
        dash: hose dash size.
        system: 24DEG, ORFS or JIC swivel.
        size: fitting size of the swivel end.
    """

    MATERIAL: ClassVar[str] = "zinc-plated steel"

    def __init__(self, hose: OneOf[_HOSE_TYPES] = "2SN", dash: int = 8,
                 system: OneOf[["24DEG", "ORFS", "JIC"]] = "24DEG", size: str = "L12"):  # fmt: skip
        self._init_tracking()
        h = hose_spec(hose, dash)
        e = end_dims(system, size)
        nut = TubeNut(e.system, e.size)  # for its rear-wall position (not added)
        sl = _sleeve_dims(e)
        flow = min(h["id"] / 2 - 1.0, e.flow_r)
        if flow <= 0.5:
            raise TubeSizeMismatch(
                f"-{h['dash']} hose too small for a {e.system} {e.size} end"
            )
        if e.system == "24DEG":
            c, Rm = e.extra["cone"], e.extra["mouth_r"]
            nose_t = -0.8 * c
            r_nose = Rm + nose_t * math.tan(math.radians(12))
            front = [(flow, nose_t), (r_nose, nose_t), (Rm, 0.0), (sl["r_max"], (sl["r_max"] - Rm) / math.tan(math.radians(12))),
                     (sl["r_max"], sl["rear"]), (e.od / 2, sl["rear"])]  # fmt: skip
            shank_r = e.od / 2
        elif e.system == "ORFS":
            front = [
                (flow, 0.0),
                (sl["flange_r"], 0.0),
                (sl["flange_r"], sl["flange"]),
                (sl["shank_r"], sl["flange"]),
            ]
            shank_r = sl["shank_r"]
        else:
            r0, rt, nose = e.extra["r0"], e.extra["r_tip"], e.extra["nose"]
            front = [(rt, 0.0), (r0, -nose), (sl["flange_r"], -nose), (sl["flange_r"], sl["flange"]),
                     (sl["shank_r"], sl["flange"])]  # fmt: skip
            shank_r = sl["shank_r"]
        z_nut = nut.rear + 1.0
        f_len = round(2.2 * h["od"], 1)
        f_r = h["od"] / 2 + 2.0
        z_f0 = z_nut + 3.0
        z_f1 = z_f0 + f_len
        ins_r = h["id"] / 2
        prof = front + [(shank_r, z_f0), (f_r, z_f0), (f_r, z_f1), (h["od"] / 2, z_f1),
                        (h["od"] / 2, z_f0 + 3.0), (ins_r, z_f0 + 3.0), (ins_r, z_f1 + 2.0),
                        (flow, z_f1 + 2.0)]  # fmt: skip
        if e.system == "JIC":
            prof = prof + [(flow, 0.0)]
        self.revolve(prof)
        self.add_interface(FittingEnd(system=e.system, size=str(e.size), gender="female", pressure_bar=min(e.pressure_bar, h["pressure_bar"])),
                           self.anchor_at("body", (0, 0, 0), (0, 0, -1), (1, 0, 0)))  # fmt: skip
        self.add_interface(FittingEnd(system=e.system, size=str(e.size), gender="male", pressure_bar=e.pressure_bar),
                           self.anchor_at("swivel", (0, 0, 0), (0, 0, 1), (1, 0, 0)))  # fmt: skip
        self.add_interface(HoseSocket(hose=h["hose"], dash=h["dash"], depth=f_len - 3.0),
                           self.anchor_at("hose", (0, 0, z_f1), (0, 0, 1), (1, 0, 0)))  # fmt: skip
        self.end, self.hose, self.length = e, h, z_f1 + 2.0
        self.ferrule_length, self.ferrule_r = f_len, f_r
        self.estimated = [ESTIMATED_HOSE] + list(e.estimated)
        self.paint(COLOURS["ferrule"])

    def __bom__(self):
        return bom(self, designation=f"Hose stem {self.hose['hose']} -{self.hose['dash']} x {self.end.system} {self.end.size} female swivel",
                   category="Hydraulics/Hose")  # fmt: skip


@assembly(
    category="Hydraulics/Hose",
    name="Hose fitting (crimp, swivel)",
    standard="ISO 12151 forms",
    description="Crimp hose fitting with a female swivel: stem + ferrule and the swivel nut placed by connect.",
    configurations={
        "2SN -8 x 24 deg L12": dict(hose="2SN", dash=8, system="24DEG", size="L12"),
        "R12 -12 x ORFS -12": dict(hose="R12", dash=12, system="ORFS", size="-12"),
    },
)
class HoseFitting(Assembly):
    """Exposes ``body`` (female FittingEnd, connect it to a male body end)
    and ``hose`` (HoseSocket).

    Args:
        hose: hose type.
        dash: hose dash size.
        system: 24DEG, ORFS or JIC.
        size: fitting size.
    """

    def __init__(self, hose: OneOf[_HOSE_TYPES] = "2SN", dash: int = 8,
                 system: OneOf[["24DEG", "ORFS", "JIC"]] = "24DEG", size: str = "L12"):  # fmt: skip
        stem = named(HoseStem(hose, dash, system, size), "stem")
        nut = named(TubeNut(stem.end.system, stem.end.size), "swivel_nut")
        self.ground(stem)
        self.connect(nut.interface("body"), stem.interface("swivel"))
        self.expose(stem.interface("body"), as_="body")
        self.expose(stem.interface("hose"), as_="hose")
        self.stem, self.nut = stem, nut
        self.pressure_bar = min(stem.end.pressure_bar, stem.hose["pressure_bar"])

    def __bom__(self):
        return {
            "designation": f"Hose fitting -{self.stem.hose['dash']} {self.stem.end.system} {self.stem.end.size}",
            "explode": True,
        }


@assembly(
    category="Hydraulics/Hose",
    name="Hose assembly",
    standard="EN 853 / EN 857 / SAE J517 hose, ISO 12151 fittings",
    description="Hose between two crimp swivel fittings along a route of lines and arcs; checks bend radius, pressure rating and flow velocity.",
    configurations={
        "2SN -8, U-loop, 24 deg L12": dict(
            hose="2SN",
            dash=8,
            system="24DEG",
            size="L12",
            points=[(0, 0, 0), (0, 0, 250), (400, 0, 250), (400, 0, 0)],
            bend_radius=180,
        ),
        "R12 -12 ORFS straight": dict(
            hose="R12",
            dash=12,
            system="ORFS",
            size="-12",
            points=[(0, 0, 0), (0, 0, 500)],
        ),
        "2SC -6 tight (fails bend check)": dict(
            hose="2SC",
            dash=6,
            system="24DEG",
            size="L10",
            points=[(0, 0, 0), (0, 0, 200), (150, 0, 200)],
            bend_radius=40,
        ),
    },
    featured=True,
    example={
        "hose": "2SN",
        "dash": 8,
        "system": "24DEG",
        "size": "L12",
        "points": [(0, 0, 0), (0, 0, 250), (400, 0, 250), (400, 0, 0)],
        "bend_radius": 180,
    },
)
class HoseAssembly(Assembly):
    """A hose assembly. ``points`` is the hose centre line from one hose
    end (inside fitting ``a``'s ferrule) to the other (assembly frame). Exposes ``a`` / ``b`` (female FittingEnds).

    Hose routes are polylines with arcs of ``bend_radius`` (no free-form
    hose sag: see the README simplifications).

    Args:
        hose: 1SN, 2SN, 2SC, R1AT, R2AT, R12.
        dash: hose dash size.
        system: swivel system of both fittings.
        size: swivel size.
        points: centre line between the ferrules (mm).
        bend_radius: hose bend radius (default: the minimum bend radius).
        system_pressure_bar: system pressure for the rating check.
        safety: factor on the system pressure.
        flow_lpm: flow for the velocity check.
        line: suction, return or pressure.
        a_x: x axis of hose end ``a``: the x axis of the male end fitting
            ``a`` connects to, when ``points`` are in the parent's frame.
    """

    def __init__(
        self,
        hose: OneOf[_HOSE_TYPES] = "2SN",
        dash: int = 8,
        system: OneOf[["24DEG", "ORFS", "JIC"]] = "24DEG",
        size: str = "L12",
        points: List[Tuple[float, float, float]] = ((0, 0, 0), (0, 0, 400)),
        bend_radius: Optional[float] = None,
        system_pressure_bar: Optional[float] = None,
        safety: Num(min=1, max=4, step=0.05) = 1.0,
        flow_lpm: Optional[float] = None,
        line: OneOf[["pressure", "return", "suction"]] = "pressure",
        a_x: Optional[Tuple[float, float, float]] = None,
    ):
        body = named(Hose(hose, dash, points, bend_radius, a_x), "hose")
        self.ground(body)
        fa = named(HoseFitting(hose, dash, system, size), "fitting_a")
        fb = named(HoseFitting(hose, dash, system, size), "fitting_b")
        self.connect(fa.interface("hose"), body.interface("a"))
        self.connect(fb.interface("hose"), body.interface("b"))
        self.expose(fa.interface("body"), as_="a")
        self.expose(fb.interface("body"), as_="b")
        self.hose, self.fitting_a, self.fitting_b = body, fa, fb
        self.spec = body.spec
        self.pressure_bar = min(body.spec["pressure_bar"], fa.pressure_bar)
        self.system_pressure_bar, self.safety = system_pressure_bar, float(safety)
        self.flow_lpm, self.line = flow_lpm, line
        stem = fa.stem
        self.length = round(
            body.developed_length + 2 * (stem.length - stem.ferrule_length + 3.0), 1
        )

    def __checks__(self):
        h, out = self.spec, []
        name = self.hose.name.value
        if self.hose.bends and self.hose.bend_radius < h["min_bend_radius"] - 1e-9:
            out.append(issue("error", "hydraulics.bend_radius",
                             f"{h['standard']} -{h['dash']} hose bent on R{self.hose.bend_radius:g} < minimum bend radius R{h['min_bend_radius']:g}",
                             components=[name], delta={"radius": self.hose.bend_radius, "min": h["min_bend_radius"]},
                             fix=f"route with R >= {h['min_bend_radius']:g} mm, use a 2SC / R12 hose or an elbow fitting"))  # fmt: skip
        else:
            out.append(issue("info", "hydraulics.bend_radius", f"hose bends R{self.hose.bend_radius:g} >= R{h['min_bend_radius']:g}",
                             components=[name]))  # fmt: skip
        for f in (
            pressure_issue(self.pressure_bar, self.system_pressure_bar, self.safety,
                           f"{h['standard']} -{h['dash']} hose assembly", components=[name]),
            velocity_issue(self.flow_lpm, h["id"], self.line, components=[name]),
        ):  # fmt: skip
            if f:
                out.append(f)
        return out

    def __bom__(self):
        h = self.spec
        return {
            "designation": f"Hose assembly {h['standard']} -{h['dash']} L={self.length:g} mm",
            "explode": True,
        }
