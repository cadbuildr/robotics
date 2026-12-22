"""Push-to-connect fittings, collets, tubing, silencers and flow controls.

Push-in fittings (tube OD 4 / 6 / 8 / 10 / 12 mm) are assemblies of a
body part and one :class:`PushInCollet` per tube port. Interfaces:
``thread`` (:class:`~.interfaces.FittingThread`, the seating face on the
port, +Z away from the thread) and ``tube`` / ``tube_1`` / ``tube_2``
(:class:`~.interfaces.TubePort`, the release-button face; ``depth`` = the
catalogue insertion depth M), so ``asm.connect(tube.interface("end_a"),
fitting.interface("tube"))`` seats the tube M deep and refuses a tube of
another OD.

Body dimensions (H, D / D1 / D2, L / L1 / L2, A, M, mounting / panel
holes): SMC KQ2 catalogue (sources in :mod:`.tables`). The installed
reference A and the overall L give the engaged thread length L - A
(straight) and L2 - (A - D1 / 2) (elbow), which agree for the same thread,
so the catalogue's A is the height above the port face once installed.
Threads: R (ISO 7-1, as catalogued), G (ISO 228-1) and NPT (ASME B1.20.1)
on the same body (Estimated for G / NPT: SMC's G / NPT bodies differ by a
few tenths).
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Literal, Optional

from cadbuildr.foundation import Assembly, Axis, Circle, Lathe, Line, Point, Sketch
from cadbuildr.foundation.interfaces import Interface, PlaneFace, mate_rule
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import assembly, part

from ._common import bom, int_key, pick
from ._geom import COLOURS, PneumaticPart, anchor_at, hex_coords, named
from .errors import TubeSizeMismatch, unknown
from .interfaces import FittingThread, TubeEnd, TubePort
from .tables import KQ2E, KQ2H, KQ2L, KQ2T, TUBE_ODS, TUBING
from .threads import PIPE_SIZES, thread_spec

__all__ = [
    "BulkheadNut",
    "FlowControlValve",
    "PneumaticTube",
    "PushInCollet",
    "PushInFitting",
    "PushInFittingBody",
    "Silencer",
    "TubeBend",
    "fitting_thread",
]


class ColletSeat(Interface):
    """Collet bore of a push-in body (+Z out of the port)."""

    PARAMS = ("od",)
    ROLE = "female"
    AXISYMMETRIC = True


class ColletFlange(Interface):
    """Underside of a collet's release button (+Z into the body)."""

    PARAMS = ("od",)
    ROLE = "male"
    AXISYMMETRIC = True


mate_rule(ColletFlange, ColletSeat, equal=["od"])(None)


def fitting_thread(thread: str) -> str:
    """Normalise a fitting thread: ``"1/8"`` / ``"R1/8"`` -> ``"R1/8"``,
    ``"G1/8"``, ``"1/8 NPT"``. Only 1/8 .. 1/2 are catalogued."""
    t = str(thread).strip()
    if t in PIPE_SIZES:
        t = "R" + t
    spec = thread_spec(t)
    if spec.family not in ("R", "G", "NPT") or spec.nominal not in PIPE_SIZES:
        raise unknown(
            "push-in fitting thread",
            thread,
            ["R1/8", "G1/4", "1/4 NPT", "R3/8", "G1/2"],
        )
    return spec.designation


@part(
    category="Pneumatics/Fittings/Parts",
    name="Push-in collet",
    description="Release button with a slotted collet sleeve (4 fingers) that grips the tube in a push-in fitting.",
    configurations={"6 mm": dict(od=6), "10 mm": dict(od=10)},
)
class PushInCollet(PneumaticPart):
    """Push-in collet. Frame: button face on z = 0 (+Z out of the fitting),
    sleeve toward -Z; ``flange`` (``ColletFlange``) under the button.

    Estimated: button OD min(body - 0.6, OD + 3.4), 2 mm high, 1.5 mm proud
    of the body; sleeve OD + 1.6 mm, 0.45 x M long, 4 slots 0.8 mm wide
    over 60 % of the sleeve (the stainless claw ring is not modelled).

    Args:
        od: tube outside diameter.
        body_d: fitting body diameter at the port (limits the button).
        depth: insertion depth M of the fitting.
    """

    MATERIAL: ClassVar[str] = "POM"

    def __init__(
        self, od: OneOf[list(TUBE_ODS)] = 6, body_d: float = 9.7, depth: float = 13.3
    ):
        self._init_tracking()
        od, body_d, depth = float(od), float(body_d), float(depth)
        button = min(body_d - 0.6, od + 3.4)
        bh, proud, sleeve = 2.0, 1.5, od + 1.6
        sl = 0.45 * depth
        ri = od / 2 + 0.05
        self.lathe(
            [
                (ri, 0),
                (button / 2, 0),
                (button / 2, -bh),
                (sleeve / 2, -bh),
                (sleeve / 2, -bh - sl),
                (ri, -bh - sl),
            ]
        )
        slot_len = 0.6 * sl
        for k in range(2):  # two through-cuts = 4 slots
            plane = self.xz() if k == 0 else self.yz()
            self.box(
                -0.4,
                0.4,
                -bh - sl - 0.1,
                -bh - sl + slot_len,
                -sleeve,
                sleeve,
                plane=plane,
                cut=True,
                track=False,
            )
        self._track(-4 * 0.8 * (sleeve / 2 - ri) * slot_len)
        fl = anchor_at(self, "flange", (0, 0, -bh), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(ColletFlange(od=od), fl)
        self.od, self.button_d, self.proud = od, button, proud
        self.paint(COLOURS["blue"])

    def __bom__(self):
        return {"exclude": True}  # part of the fitting's BOM line


_BUTTON_H, _PROUD = 2.0, 1.5  # Estimated collet button height / protrusion


def _steinmetz_half(r: float) -> float:
    """Volume shared by a cylinder of radius r and a perpendicular branch of
    the same radius starting on its axis (half the Steinmetz bicylinder)."""
    return 8.0 * r**3 / 3.0


@part(
    category="Pneumatics/Fittings/Parts",
    name="Push-in fitting body",
    description="Nickel-plated brass body of a push-in fitting (straight, elbow, tee, bulkhead) with its collet bores, tube bores and flow passage.",
    configurations={
        "Straight 6 mm R1/8": dict(kind="straight", tube_od=6, thread="R1/8")
    },
)
class PushInFittingBody(PneumaticPart):
    """Fitting body (see the module doc for the sources).

    Frames: straight / elbow: the port face (``thread``) on z = 0, the male
    thread below; tee: run along X through the origin, branch along +Y;
    bulkhead: the panel face on z = 0 (``panel``, flange above), body
    thread T toward -Z. Each tube port has a ``collet_*`` anchor
    (``ColletSeat``, the button recess floor) and a ``tube*`` anchor
    (``TubePort`` on the button face, ``depth`` = M).

    Estimated: hex height max(0.25 A, 4 mm); collet button 2 mm high,
    1.5 mm proud, sleeve OD + 1.6 x 0.45 M; elbow back end at -D2 / 2;
    tee mounting lug omitted; bulkhead flange hex H x 3.5 mm, body thread T
    over panel + nut + 2 mm, nut height 0.35 T.

    Args:
        kind: straight, elbow, tee or bulkhead.
        tube_od: tube outside diameter.
        thread: male thread for straight / elbow (R / G / NPT 1/8 .. 1/2).
        panel_thickness: bulkhead panel thickness (where the nut seats).
    """

    MATERIAL: ClassVar[str] = "nickel-plated brass"

    def __init__(
        self,
        kind: Literal["straight", "elbow", "tee", "bulkhead"] = "straight",
        tube_od: OneOf[list(TUBE_ODS)] = 6,
        thread: str = "R1/8",
        panel_thickness: float = 3.0,
    ):
        self._init_tracking()
        od = int_key({k: 1 for k in TUBE_ODS}, tube_od, "tube OD")
        self.kind, self.tube_od, self.ports = kind, od, []
        if kind in ("straight", "elbow"):
            designation = fitting_thread(thread)
            spec = thread_spec(designation)
            table = KQ2H if kind == "straight" else KQ2L
            m = pick(
                table,
                (od, spec.nominal),
                f"KQ2{'H' if kind == 'straight' else 'L'} (tube OD, thread size)",
            )
            self.thread = designation
            (self._straight if kind == "straight" else self._elbow)(m, spec)
        elif kind == "tee":
            self.thread = None
            self._tee(pick(KQ2T, od, "KQ2T tube OD"))
        elif kind == "bulkhead":
            self.thread = None
            self._bulkhead(pick(KQ2E, od, "KQ2E tube OD"), float(panel_thickness))
        else:
            raise ValueError(
                f"PushInFittingBody: kind must be straight, elbow, tee or bulkhead, got {kind!r}"
            )
        self.paint(COLOURS["chrome"])

    # -- helpers --------------------------------------------------------- #
    def _thread_down(self, spec, t, port):
        """Male thread from z = 0 down to -t (cosmetic) and its seat."""
        if port / 2 >= spec.minor_external / 2 - 0.5:
            raise ValueError(f"fitting passage {port} too large for {spec.designation}")
        self.external_thread_z(spec.designation, 0.0, t, anchor="thread", direction=-1)
        seat = anchor_at(self, "thread", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
        self.add_interface(FittingThread(thread=spec.designation), seat)

    def _port_anchors(self, name, tube_name, face_pos, axis, M, body_d):
        """ColletSeat at the recess floor, TubePort on the button face."""
        floor = tuple(p - (_BUTTON_H) * a for p, a in zip(face_pos, axis))
        xa = (0, 0, 1) if abs(axis[2]) < 0.9 else (1, 0, 0)
        self.add_interface(
            ColletSeat(od=self.tube_od),
            anchor_at(self, name, floor, z_axis=axis, x_axis=xa),
        )
        self.add_interface(
            TubePort(od=self.tube_od, depth=M),
            anchor_at(self, tube_name, face_pos, z_axis=axis, x_axis=xa),
        )
        self.ports.append((name, M, body_d))

    def _port_profile(self, z_face, M, body_d, port, z_end, d=1):
        """Inner cut profile (r, z) of a port along +Z (d = 1) or -Z (d = -1)
        whose button face is at z_face."""
        od = self.tube_od
        button, sleeve, sl = min(body_d - 0.6, od + 3.4), od + 1.6, 0.45 * M
        recess = _BUTTON_H - _PROUD
        s_body = _PROUD  # depth of the body face below the button face
        rows = [  # (radius, depth below the button face) going inward
            (button / 2, s_body), (button / 2, s_body + recess), (sleeve / 2, s_body + recess),
            (sleeve / 2, s_body + recess + sl), (od / 2 + 0.05, s_body + recess + sl), (od / 2 + 0.05, M),
            (port / 2, M), (port / 2, abs(z_face - z_end)),
        ]  # fmt: skip
        pts = (
            [(0.0, z_face - d * s_body)]
            + [(r, z_face - d * s) for r, s in rows]
            + [(0.0, z_end)]
        )
        self.lathe(pts, cut=True)

    # -- kinds ----------------------------------------------------------- #
    def _straight(self, m, spec):
        A, L, H, D, M, port = m["A"], m["L"], m["H"], m["D"], m["M"], m["port"]
        t = L - A
        self._thread_down(spec, t, port)
        hh = max(0.25 * A, 4.0)
        coords, area = hex_coords(H)
        self.prism(coords, 0.0, hh, area=area)
        self.lathe([(0, hh), (D / 2, hh), (D / 2, A - _PROUD), (0, A - _PROUD)])
        self._port_profile(A, M, D, port, -t)
        self._port_anchors("collet", "tube", (0, 0, A), (0, 0, 1), M, D)
        self.height, self.engaged_thread = A, t

    def _elbow(self, m, spec):
        A, H, D1, D2, L1, L2, M, port = (
            m[k] for k in ("A", "H", "D1", "D2", "L1", "L2", "M", "port")
        )
        R1 = D1 / 2
        zc = A - R1  # tube axis height above the port face
        t = L2 - zc
        self._thread_down(spec, t, port)
        hh = max(0.25 * zc, 4.0)
        coords, area = hex_coords(H)
        self.prism(coords, 0.0, hh, area=area)
        z_sp = zc - math.sqrt(max(R1 * R1 - (D2 / 2) ** 2, 0.0))
        self.lathe([(0, hh), (D2 / 2, hh), (D2 / 2, z_sp), (0, z_sp)])
        plane = self.yz()  # u = y, v = z, extruded along +X
        x_body = L1 - _PROUD
        self.disc(R1, -D2 / 2, x_body, cx=0.0, cy=zc, plane=plane)
        self.disc(port / 2, -t, z_sp, cut=True)
        od = self.tube_od
        button, sleeve, sl = min(D1 - 0.6, od + 3.4), od + 1.6, 0.45 * M
        recess = _BUTTON_H - _PROUD
        x_t = L1 - M
        for r, x0, x1 in ((button / 2, x_body - recess, x_body), (sleeve / 2, x_body - recess - sl, x_body - recess),
                          (od / 2 + 0.05, x_t, x_body - recess - sl), (port / 2, 0.0, x_t)):  # fmt: skip
            self.disc(r, x0, x1, cx=0.0, cy=zc, plane=plane, cut=True)
        self._port_anchors("collet", "tube", (L1, 0, zc), (1, 0, 0), M, D1)
        self.height, self.engaged_thread, self.reach = A, t, L1

    def _tee(self, m):
        D, L1, L2, M, port = m["D"], m["L1"], m["L2"], m["M"], m["port"]
        R, od = D / 2, self.tube_od
        yz, xz = self.yz(), self.xz()  # yz: extrude along +X; xz: along -Y
        self.disc(R, -(L1 - _PROUD), L1 - _PROUD, plane=yz)
        self.disc(R, -(L2 - _PROUD), 0.0, plane=xz, track=False)
        self._track(math.pi * R * R * (L2 - _PROUD) - _steinmetz_half(R))
        button, sleeve, sl = min(D - 0.6, od + 3.4), od + 1.6, 0.45 * M
        recess = _BUTTON_H - _PROUD
        for name, tube, axis, face in (("collet", "tube", (1, 0, 0), L1), ("collet_1", "tube_1", (-1, 0, 0), L1),
                                       ("collet_2", "tube_2", (0, 1, 0), L2)):  # fmt: skip
            body = face - _PROUD
            for r, s0, s1 in ((button / 2, body - recess, body), (sleeve / 2, body - recess - sl, body - recess),
                              (od / 2 + 0.05, face - M, body - recess - sl), (port / 2, 0.0, face - M)):  # fmt: skip
                if axis == (1, 0, 0):
                    self.disc(r, s0, s1, plane=yz, cut=True, track=False)
                elif axis == (-1, 0, 0):
                    self.disc(r, -s1, -s0, plane=yz, cut=True, track=False)
                else:
                    self.disc(r, -s1, -s0, plane=xz, cut=True, track=False)
                self._track(-math.pi * r * r * (s1 - s0))
            self._port_anchors(name, tube, tuple(face * v for v in axis), axis, M, D)
        self.reach = L1

    def _bulkhead(self, m, panel):
        od = self.tube_od
        T = thread_spec(m["T"])
        L, H, M, port = m["L"], m["H"], m["M"], m["port"]
        if not 0 < panel <= m["panel"]:
            raise ValueError(
                f"bulkhead {od} mm: panel thickness {panel:g} outside 0 .. {m['panel']:g} mm"
            )
        nut_h = round(0.35 * T.major, 1)
        tl = m["panel"] + nut_h + 2.0
        fl = 3.5
        z_bf_bot, z_bf_top = -tl, L - tl  # button faces
        coords, area = hex_coords(H)
        self.prism(coords, 0.0, fl, area=area)
        D = T.major
        self.lathe(
            [(0, fl), (D / 2, fl), (D / 2, z_bf_top - _PROUD), (0, z_bf_top - _PROUD)]
        )
        self.external_thread_z(
            T.designation, 0.0, tl - 2 * _PROUD, anchor="body_thread", direction=-1
        )
        z_tip = -(tl - 2 * _PROUD)
        self.lathe(
            [
                (0, z_tip),
                (T.minor_external / 2, z_tip),
                (T.minor_external / 2, z_bf_bot + _PROUD),
                (0, z_bf_bot + _PROUD),
            ]
        )
        mid = (z_bf_top + z_bf_bot) / 2
        self._port_profile(z_bf_top, M, D, port, mid, d=1)
        self._port_profile(z_bf_bot, M, D, port, mid, d=-1)
        self._port_anchors("collet", "tube", (0, 0, z_bf_top), (0, 0, 1), M, D)
        self._port_anchors("collet_1", "tube_1", (0, 0, z_bf_bot), (0, 0, -1), M, D)
        pa = anchor_at(self, "panel", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(PlaneFace(name="panel"), pa)
        ns = anchor_at(
            self, "nut_seat", (0, 0, -panel), z_axis=(0, 0, 1), x_axis=(1, 0, 0)
        )
        self.add_interface(PanelNutSeat(thread=T.designation), ns)
        self.body_thread, self.panel_hole, self.max_panel, self.nut_height = (
            T.designation,
            m["hole"],
            m["panel"],
            nut_h,
        )
        self.nut_af, self.panel_thickness = H, panel

    def __bom__(self):
        return {"exclude": True}


class PanelNutSeat(Interface):
    """Where a bulkhead nut seats under the panel (+Z toward the panel)."""

    PARAMS = ("thread",)
    ROLE = "female"
    AXISYMMETRIC = True


class PanelNut(Interface):
    """Bearing face of a bulkhead nut (+Z out of the face)."""

    PARAMS = ("thread",)
    ROLE = "male"
    AXISYMMETRIC = True


mate_rule(PanelNut, PanelNutSeat, equal=["thread"])(None)


@part(
    category="Pneumatics/Fittings/Parts",
    name="Bulkhead nut",
    description="Hex nut of a bulkhead union (thread T, A/F H).",
    configurations={"6 mm (M14x1)": dict(tube_od=6)},
)
class BulkheadNut(PneumaticPart):
    """Bulkhead nut. Frame: bearing face on z = 0 (``face``), body to
    z = -h. SMC KQ2E: T, H; Estimated: height 0.35 T.

    Args:
        tube_od: tube OD of the bulkhead union.
    """

    MATERIAL: ClassVar[str] = "nickel-plated brass"

    def __init__(self, tube_od: OneOf[list(TUBE_ODS)] = 6):
        m = pick(KQ2E, int_key(KQ2E, tube_od, "KQ2E tube OD"), "KQ2E tube OD")
        T = thread_spec(m["T"])
        self._init_tracking()
        h = round(0.35 * T.major, 1)
        coords, area = hex_coords(m["H"])
        self.prism(coords, -h, 0.0, area=area)
        bottom = anchor_at(
            self, "bottom", (0, 0, -h), z_axis=(0, 0, -1), x_axis=(1, 0, 0)
        )
        self.threaded_port(bottom, T.designation, depth=h)
        face = anchor_at(self, "face", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        self.add_interface(PanelNut(thread=T.designation), face)
        self.thread, self.height = T.designation, h
        self.paint(COLOURS["chrome"])

    def __bom__(self):
        return {"exclude": True}


_KIND_CODE = {"straight": "H", "elbow": "L", "tee": "T", "bulkhead": "E"}


@assembly(
    category="Pneumatics/Fittings",
    name="Push-in fitting",
    standard="SMC KQ2 dimensions; R (ISO 7-1) / G (ISO 228-1) / NPT threads",
    description="Push-to-connect fitting for 4-12 mm tube: straight male connector, male elbow, union tee or bulkhead union, with collets and TubePort interfaces that check the tube OD.",
    configurations={
        "Straight 6 mm R1/8": dict(kind="straight", tube_od=6, thread="R1/8"),
        "Elbow 8 mm G1/4": dict(kind="elbow", tube_od=8, thread="G1/4"),
        "Tee 6 mm": dict(kind="tee", tube_od=6),
        "Bulkhead 10 mm": dict(kind="bulkhead", tube_od=10),
        "Straight 12 mm 1/2 NPT": dict(kind="straight", tube_od=12, thread="1/2 NPT"),
    },
    featured=True,
)
class PushInFitting(Assembly):
    """Push-in fitting: body + one collet per port (+ the nut of a
    bulkhead). Interfaces: ``thread`` (straight / elbow), ``tube`` /
    ``tube_1`` / ``tube_2``, ``panel`` (bulkhead).

    Args:
        kind: straight (KQ2H), elbow (KQ2L), tee (KQ2T) or bulkhead (KQ2E).
        tube_od: tube outside diameter (4, 6, 8, 10, 12).
        thread: male thread for straight / elbow: R1/8 .. R1/2, G1/8 .. G1/2, 1/8 .. 1/2 NPT.
        panel_thickness: bulkhead panel thickness.
        part_number: vendor number for the BOM (set by :func:`~.vendors.from_part_number`).
    """

    def __init__(
        self,
        kind: Literal["straight", "elbow", "tee", "bulkhead"] = "straight",
        tube_od: OneOf[list(TUBE_ODS)] = 6,
        thread: OneOf[
            [
                "R1/8",
                "R1/4",
                "R3/8",
                "R1/2",
                "G1/8",
                "G1/4",
                "G3/8",
                "G1/2",
                "1/8 NPT",
                "1/4 NPT",
                "3/8 NPT",
                "1/2 NPT",
            ]
        ] = "R1/8",
        panel_thickness: Num(min=0.5, max=11, step=0.5) = 3.0,
        part_number: Optional[str] = None,
    ):
        body = named(
            PushInFittingBody(
                kind=kind,
                tube_od=tube_od,
                thread=thread,
                panel_thickness=panel_thickness,
            ),
            "body",
        )
        self.ground(body)
        self.collets = []
        for port, M, body_d in body.ports:
            c = named(PushInCollet(od=body.tube_od, body_d=body_d, depth=M), f"{port}")
            self.connect(c.interface("flange"), body.interface(port))
            self.collets.append(c)
        for tube in ("tube", "tube_1", "tube_2"):
            if any(i.anchor.name.value == tube for i in body.interfaces):
                self.expose(body.interface(tube), as_=tube)
        self.nut = None
        if kind in ("straight", "elbow"):
            self.expose(body.interface("thread"), as_="thread")
        if kind == "bulkhead":
            self.nut = named(BulkheadNut(tube_od=body.tube_od), "nut")
            self.connect(self.nut.interface("face"), body.interface("nut_seat"))
            self.expose(body.interface("panel"), as_="panel")
            self.panel_hole = body.panel_hole
        self.body, self.kind, self.tube_od, self.thread = (
            body,
            kind,
            body.tube_od,
            body.thread,
        )
        self.part_number = part_number or self._smc_number()

    def _smc_number(self) -> str:
        code = _KIND_CODE[self.kind]
        if self.kind in ("tee", "bulkhead"):
            return f"KQ2{code}{self.tube_od:02d}-00A"
        spec = thread_spec(self.thread)
        n = {"1/8": "01", "1/4": "02", "3/8": "03", "1/2": "04"}[spec.nominal]
        prefix = {"R": "", "G": "G", "NPT": "N"}[spec.family]
        return f"KQ2{code}{self.tube_od:02d}-{prefix}{n}{'AS' if spec.family == 'R' else 'A'}"

    @property
    def mass_kg(self) -> float:
        parts = [self.body, *self.collets] + (
            [self.nut] if self.nut is not None else []
        )
        return sum(p.mass_kg for p in parts)

    def __bom__(self):
        what = {
            "straight": "male connector",
            "elbow": "male elbow",
            "tee": "union tee",
            "bulkhead": "bulkhead union",
        }[self.kind]
        thread = f" {self.thread}" if self.thread else ""
        vendor = "Festo" if str(self.part_number).startswith("QS") else "SMC"
        return {
            "designation": f"Push-in {what} {self.tube_od} mm{thread}",
            "part_number": self.part_number,
            "category": "Pneumatics/Fittings",
            "procurement": "buy",
            "explode": False,
            "vendors": [{"vendor": vendor, "sku": self.part_number}],
            "mass_kg": round(self.mass_kg, 4),
            "mass_source": "computed",
        }


# --------------------------------------------------------------------------- #
# Tubing
# --------------------------------------------------------------------------- #


def tube_data(material: str, od: Any):
    mat = {
        "PU": "PU",
        "polyurethane": "PU",
        "PA": "PA",
        "nylon": "PA",
        "PA12": "PA",
    }.get(str(material))
    if mat is None:
        raise unknown("tube material", material, ["PU", "PA"])
    od = int_key({k: 1 for k in TUBE_ODS}, od, "tube OD")
    return mat, od, TUBING[(mat, od)]


@part(
    category="Pneumatics/Tubing",
    name="Pneumatic tube",
    standard="SMC TU (PU) / T (PA 12) metric tubing",
    description="Straight polyurethane or nylon tube, OD 4-12 mm, with TubeEnd interfaces at both ends and its minimum bending radius.",
    configurations={
        "PU 6 x 4, 500 mm": dict(od=6, material="PU", length=500),
        "PA 8 x 6, 1 m": dict(od=8, material="PA", length=1000),
    },
)
class PneumaticTube(PneumaticPart):
    """Straight tube along +Z from z = 0 to ``length``; ``end_a`` (z = 0,
    +Z out = -Z) and ``end_b``. ``min_bend_radius`` from the vendor table.

    SMC TU / T catalogues: OD, ID, minimum bending radius at 20 degC.

    Args:
        od: outside diameter (4, 6, 8, 10, 12).
        material: PU (polyurethane, SMC TU) or PA (nylon 12, SMC T).
        length: cut length.
    """

    MATERIAL: ClassVar[str] = "PU"

    def __init__(
        self,
        od: OneOf[list(TUBE_ODS)] = 6,
        material: Literal["PU", "PA"] = "PU",
        length: Num(min=5, max=50000) = 500,
    ):
        mat, od, t = tube_data(material, od)
        self._init_tracking("PU" if mat == "PU" else "PA12")
        length = float(length)
        if length <= 0:
            raise ValueError("PneumaticTube: length must be > 0")
        self.lathe(
            [(t["ID"] / 2, 0), (od / 2, 0), (od / 2, length), (t["ID"] / 2, length)]
        )
        a = anchor_at(self, "end_a", (0, 0, 0), z_axis=(0, 0, -1), x_axis=(1, 0, 0))
        b = anchor_at(self, "end_b", (0, 0, length), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
        for anc in (a, b):
            self.add_interface(TubeEnd(od=od, material=mat), anc)
        self.od, self.id, self.length, self.tube_material = od, t["ID"], length, mat
        self.min_bend_radius, self.model = t["min_bend"], t["model"]
        self.paint(COLOURS["PU"] if mat == "PU" else COLOURS["PA12"])

    def __bom__(self):
        return bom(
            self,
            designation=f"{self.tube_material} tube {self.od}x{self.id:g}",
            part_number=self.model,
            stock=self.model,
            unit="m",
            quantity=round(self.length / 1000.0, 3),
            procurement="stock",
            vendors=[{"vendor": "SMC", "sku": self.model, "per": "m"}],
            category="Pneumatics/Tubing",
            extra={"min_bend_radius_mm": self.min_bend_radius},
        )

    @staticmethod
    def for_port(port_od: float, od: float, material: str = "PU", length: float = 500):
        """A tube for a port of ``port_od``; :class:`~.errors.TubeSizeMismatch`
        when ``od`` differs."""
        if float(port_od) != float(od):
            raise TubeSizeMismatch(
                f"a {od:g} mm tube does not fit a {port_od:g} mm push-in port; use a {port_od:g} mm tube"
            )
        return PneumaticTube(od=od, material=material, length=length)


@part(
    category="Pneumatics/Tubing",
    name="Tube bend",
    description="Tube bent on a radius (torus sector); __checks__ flags a radius below the tube's minimum bending radius.",
    configurations={
        "PU 6 mm R30 90 deg": dict(od=6, material="PU", radius=30, angle=90)
    },
)
class TubeBend(PneumaticPart):
    """Bent tube: centreline on a circle of ``radius`` about the part Z axis
    in the XY plane, from ``end_a`` at (radius, 0, 0) (+Z out = -Y) over
    ``angle`` degrees counter-clockwise to ``end_b``.

    Args:
        od: outside diameter.
        material: PU or PA.
        radius: centreline bend radius.
        angle: bend angle in degrees.
    """

    MATERIAL: ClassVar[str] = "PU"

    def __init__(
        self,
        od: OneOf[list(TUBE_ODS)] = 6,
        material: Literal["PU", "PA"] = "PU",
        radius: Num(min=5, max=1000) = 30,
        angle: Num(min=1, max=360) = 90,
    ):
        mat, od, t = tube_data(material, od)
        self._init_tracking("PU" if mat == "PU" else "PA12")
        radius, angle = float(radius), float(angle)
        if radius <= od / 2:
            raise ValueError(f"TubeBend: radius {radius:g} <= tube radius {od / 2:g}")
        for r, cut in ((od / 2, False), (t["ID"] / 2, True)):
            s = Sketch(self.xz())
            shape = Circle(Point(s, radius, 0.0), r)
            axis = Axis(Line(s.origin, Point(s, 0, 1)))
            self.add_operation(Lathe(shape, axis, cut=cut, angle=angle))
            v = 2 * math.pi * radius * math.pi * r * r * angle / 360.0
            self._track(-v if cut else v)
        a = math.radians(angle)
        ea = anchor_at(
            self, "end_a", (radius, 0, 0), z_axis=(0, -1, 0), x_axis=(0, 0, 1)
        )
        eb = anchor_at(self, "end_b", (radius * math.cos(a), radius * math.sin(a), 0),
                       z_axis=(-math.sin(a), math.cos(a), 0), x_axis=(0, 0, 1))  # fmt: skip
        for anc in (ea, eb):
            self.add_interface(TubeEnd(od=od, material=mat), anc)
        self.od, self.radius, self.angle, self.tube_material = od, radius, angle, mat
        self.min_bend_radius, self.model = t["min_bend"], t["model"]
        self.length = 2 * math.pi * radius * angle / 360.0
        self.paint(COLOURS["PU"] if mat == "PU" else COLOURS["PA12"])

    def __checks__(self):
        if self.radius < self.min_bend_radius:
            return [
                {
                    "severity": "error",
                    "code": "pneumatics.bend_radius",
                    "message": f"{self.model} bent on R{self.radius:g} < minimum bending radius {self.min_bend_radius:g} mm (kinks / flattens)",
                    "delta": {
                        "radius": self.radius,
                        "min_bend_radius": self.min_bend_radius,
                    },
                    "fix": f"bend on R >= {self.min_bend_radius:g} mm, use PU tubing or an elbow fitting",
                }
            ]
        return []

    def __bom__(self):
        return bom(
            self,
            designation=f"{self.tube_material} tube {self.od} mm (bent R{self.radius:g})",
            part_number=self.model,
            unit="m",
            quantity=round(self.length / 1000.0, 3),
            procurement="stock",
            category="Pneumatics/Tubing",
        )


# --------------------------------------------------------------------------- #
# Silencers and flow controls
# --------------------------------------------------------------------------- #


@part(
    category="Pneumatics/Fittings",
    name="Silencer (sintered bronze)",
    description="Exhaust silencer: male thread, hex, sintered bronze cone-ended body.",
    configurations={
        "G1/8": dict(thread="G1/8"),
        "G1/4": dict(thread="G1/4"),
        "M5": dict(thread="M5"),
    },
)
class Silencer(PneumaticPart):
    """Silencer. Frame: seating face on z = 0 (``thread``, +Z away from the
    thread), thread below.

    Estimated (no dimension table used): hex A/F 1.1 x thread major,
    body diameter 1.25 x major, body length 2.2 x major with a 30 degree
    cone end; G thread length per ISO 228 practice (:mod:`.threads`).

    Args:
        thread: port thread (M5, G1/8 .. G1/2, R1/8 .. R1/2).
    """

    MATERIAL: ClassVar[str] = "sintered bronze"

    def __init__(
        self,
        thread: OneOf[
            ["M5", "G1/8", "G1/4", "G3/8", "G1/2", "R1/8", "R1/4", "R3/8", "R1/2"]
        ] = "G1/8",
    ):
        spec = thread_spec(thread)
        self._init_tracking()
        t = spec.male_length() if spec.family != "metric" else 4.0
        self.external_thread_z(spec.designation, 0.0, t, anchor="thread", direction=-1)
        d = spec.major
        af = round(1.1 * d + 1, 1)
        hh = max(2.5, 0.25 * d)
        coords, area = hex_coords(af)
        self.prism(coords, 0.0, hh, area=area)
        R, Lb = 0.625 * d + 1, 2.2 * d
        cone = R * math.tan(math.radians(30))
        self.lathe(
            [(0, hh), (R, hh), (R, hh + Lb - cone), (0.25 * R, hh + Lb), (0, hh + Lb)]
        )
        seat = anchor_at(self, "thread", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
        self.add_interface(FittingThread(thread=spec.designation), seat)
        self.thread, self.height = spec.designation, hh + Lb
        self.paint(COLOURS["bronze"])

    def __bom__(self):
        return bom(
            self, designation=f"Silencer {self.thread}", category="Pneumatics/Fittings"
        )


@part(
    category="Pneumatics/Fittings",
    name="Flow control valve (meter-out, elbow)",
    description="One-way flow control (speed controller) with a push-in tube port: elbow body on the cylinder port, needle adjusting knob with lock nut.",
    configurations={
        "6 mm R1/8": dict(tube_od=6, thread="R1/8"),
        "8 mm R1/4": dict(tube_od=8, thread="R1/4"),
    },
)
class FlowControlValve(PneumaticPart):
    """Elbow speed controller. Frame: port face on z = 0 (``thread``), tube
    port along +X (``tube``), needle knob on top (+Z).

    Estimated (SMC AS-F style, no dimension table used): elbow body from
    the KQ2L table of the same tube / thread; needle stem 0.6 D1 on top,
    knurled knob D1 x 0.8 D1, lock nut hex 1.1 D1. The check valve and the
    needle are not modelled (internal).

    Args:
        tube_od: tube OD of the push-in port.
        thread: male thread (R / G / NPT 1/8 .. 1/2).
        direction: ``meter-out`` (cylinder-side mounting) or ``meter-in``.
    """

    MATERIAL: ClassVar[str] = "nickel-plated brass"

    def __init__(
        self,
        tube_od: OneOf[list(TUBE_ODS)] = 6,
        thread: str = "R1/8",
        direction: Literal["meter-out", "meter-in"] = "meter-out",
    ):
        if direction not in ("meter-out", "meter-in"):
            raise ValueError(
                f"FlowControlValve: direction must be meter-out or meter-in, got {direction!r}"
            )
        designation = fitting_thread(thread)
        spec = thread_spec(designation)
        od = int_key({k: 1 for k in TUBE_ODS}, tube_od, "tube OD")
        m = pick(KQ2L, (od, spec.nominal), "flow control (tube OD, thread)")
        self._init_tracking()
        A, D1, L1, L2, M, port, H = (
            m[k] for k in ("A", "D1", "L1", "L2", "M", "port", "H")
        )
        R1 = D1 / 2
        zc = A - R1
        t = L2 - zc
        self.external_thread_z(designation, 0.0, t, anchor="thread", direction=-1)
        coords, area = hex_coords(H)
        hh = max(0.25 * zc, 4.0)
        self.prism(coords, 0.0, hh, area=area)
        self.lathe([(0, hh), (R1, hh), (R1, zc + R1), (0, zc + R1)])
        plane = self.yz()
        self.disc(R1, R1 * 0.5, L1 - 1.5, cx=0.0, cy=zc, plane=plane)
        self.disc(od / 2 + 0.05, L1 - M, L1 - 1.5, cx=0.0, cy=zc, plane=plane, cut=True)
        self.disc(port / 2, -t, zc, cut=True)
        z0 = zc + R1
        stem, knob = 0.6 * D1, D1
        nut_af = round(1.1 * D1, 1)
        coords, area = hex_coords(nut_af)
        self.prism(coords, z0, z0 + 0.35 * D1, area=area)
        self.lathe(
            [
                (0, z0 + 0.35 * D1),
                (stem / 2, z0 + 0.35 * D1),
                (stem / 2, z0 + 0.9 * D1),
                (0, z0 + 0.9 * D1),
            ]
        )
        self.lathe(
            [
                (0, z0 + 0.9 * D1),
                (knob / 2, z0 + 0.9 * D1),
                (knob / 2, z0 + 1.7 * D1),
                (0, z0 + 1.7 * D1),
            ]
        )
        seat = anchor_at(self, "thread", (0, 0, 0), z_axis=(0, 0, 1), x_axis=(1, 0, 0))
        self.add_interface(FittingThread(thread=designation), seat)
        tp = anchor_at(self, "tube", (L1, 0, zc), z_axis=(1, 0, 0), x_axis=(0, 0, 1))
        self.add_interface(TubePort(od=od, depth=M), tp)
        self.tube_od, self.thread, self.direction = od, designation, direction
        self.paint(COLOURS["chrome"])

    def __bom__(self):
        return bom(
            self,
            designation=f"Flow control {self.direction} {self.tube_od} mm {self.thread}",
            category="Pneumatics/Fittings",
        )
