"""ISO 4401 (CETOP) valve interfaces: mounting surfaces, subplates,
multi-station manifold blocks with drilled galleries, solenoid valve
keep-outs.

:func:`cut_iso4401_seat` machines a real ISO 4401 mounting surface
(sizes 03 / 05 / 07 / 08: ports P, A, B, T (T1, X, Y) at their maximum
diameter, the tapped fixing holes F1.. with cosmetic threads, the locating
pin holes G) into any :class:`~._geom.HydraulicPart` and puts a
:class:`~.interfaces.ValveSeat` on the pattern origin (bolt F1), +X along
the pattern's x axis, +Z out of the face.

:class:`Subplate` and :class:`ManifoldBlock` connect every face port to a
side / end port through real cross-drilled galleries: a straight drill
from the side port runs under the face port and the face port is drilled
down to meet it. :class:`SolenoidValveEnvelope` is the keep-out of a
directional valve sitting on the face (``ValveFace``), with the real
fixing-bolt holes through it.
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, List, Optional, Tuple

from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import COLOURS, HydraulicPart, bom
from .errors import unknown
from .interfaces import FootPlate, ValveFace, ValveSeat
from .ports import cut_port, port_spec
from .tables import ESTIMATED_4401, ISO_4401
from .threads import thread_spec

__all__ = [
    "ISO4401_SIZES",
    "ManifoldBlock",
    "SolenoidValveEnvelope",
    "Subplate",
    "cut_iso4401_seat",
    "iso4401",
]

ISO4401_SIZES = tuple(ISO_4401)
# Default work-port size per ISO 4401 size and port type.
_WORK_PORT = {
    "03": {"BSPP": "1/4", "ISO6149": "M14x1.5", "ORB": 6, "NPTF": "1/4"},
    "05": {"BSPP": "1/2", "ISO6149": "M22x1.5", "ORB": 10, "NPTF": "1/2"},
    "07": {"BSPP": "3/4", "ISO6149": "M27x2", "ORB": 12, "NPTF": "3/4"},
    "08": {"BSPP": "1", "ISO6149": "M33x2", "ORB": 16, "NPTF": "1"},
}
# Directional valve keep-out (Estimated, typical solenoid valves of the
# size: body length x width x height, solenoid diameter x length; 07 / 08
# are pilot-operated: a size 03 pilot stage sits on top).
_VALVE_ENV = {
    "03": (52.0, 46.0, 52.0, 40.0, 78.0),
    "05": (72.0, 62.0, 72.0, 50.0, 95.0),
    "07": (122.0, 91.0, 92.0, 40.0, 78.0),
    "08": (154.0, 116.0, 110.0, 40.0, 78.0),
}
ESTIMATED_VALVE = (
    "valve keep-out sizes (typical vendor valves of the size), solenoid positions"
)


def iso4401(size: Any) -> Dict[str, Any]:
    """The ISO 4401 pattern dict of a size (``"03"``, ``3``, ``"CETOP 3"``,
    ``"NG6"``)."""
    text = str(size).upper().replace("CETOP", "").replace(" ", "")
    ng = {"NG6": "03", "NG10": "05", "NG16": "07", "NG25": "08", "D03": "03", "D05": "05",
          "D07": "07", "D08": "08"}  # fmt: skip
    key = ng.get(text, text.zfill(2))
    if key not in ISO_4401:
        raise unknown("ISO 4401 size", size, list(ISO_4401) + list(ng))
    return dict(ISO_4401[key], size=key)


def pattern_centre(pat: Dict[str, Any]) -> Tuple[float, float]:
    xs = [b[1] for b in pat["bolts"]]
    ys = [b[2] for b in pat["bolts"]]
    return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2


def cut_iso4401_seat(
    part_: HydraulicPart,
    size: Any,
    origin: Tuple[float, float, float],
    *,
    port_depth: float = 10.0,
    name: str = "seat",
    ports: Optional[List[str]] = None,
    pins: bool = True,
) -> Dict[str, Any]:
    """Machine an ISO 4401 mounting surface on the part's +Z face whose
    pattern origin (bolt F1) is ``origin``. Returns ``{port: (x, y, z, d)}``
    for the face ports cut ``port_depth`` deep (``ports`` limits them)."""
    pat = iso4401(size)
    ox, oy, oz = origin
    out: Dict[str, Any] = {}
    for p, (x, y, dmax) in pat["ports"].items():
        if ports is not None and p not in ports:
            continue
        depth = port_depth if p in ("P", "A", "B", "T", "T1") else min(port_depth, 10.0)
        part_.disc(dmax / 2, oz - depth, oz, cx=ox + x, cy=oy + y, cut=True)
        out[p] = (ox + x, oy + y, oz, dmax)
    for bname, x, y, thread in pat["bolts"]:
        spec = thread_spec(thread)
        d = pat["bolt_depth"]
        part_.disc(spec.minor_internal / 2, oz - d, oz, cx=ox + x, cy=oy + y, cut=True)
        part_.record_thread(f"{name}_{bname}", spec, "internal", d)
    if pins:
        for gname, x, y, dia in pat["pins"]:
            part_.disc(dia / 2, oz - 8.0, oz, cx=ox + x, cy=oy + y, cut=True)
    part_.add_interface(
        ValveSeat(standard="ISO 4401", size=pat["size"]),
        part_.anchor_at(name, (ox, oy, oz), (0, 0, 1), (1, 0, 0)),
    )
    return out


def gallery_radius(
    start, n, run, z, verticals, wanted: float, margin: float = 0.8
) -> float:
    """Largest gallery radius (<= ``wanted``) for a horizontal drill from
    ``start`` along ``n`` (``run`` long, at height ``z``) that keeps
    ``margin`` mm of wall to every vertical drill ``(x, y, r, z_bottom)``
    reaching below it; :class:`~.errors.RoutingError` under 2 mm."""
    from .errors import RoutingError

    r = wanted
    for x, y, rv, zb in verticals:
        if zb > z + wanted:
            continue
        dx, dy = x - start[0], y - start[1]
        t = dx * n[0] + dy * n[1]
        if t < -rv or t > run + rv:
            continue
        t = min(max(t, 0.0), run)
        px, py = start[0] + t * n[0], start[1] + t * n[1]
        dist = math.hypot(x - px, y - py)
        if dist < 1e-6:
            continue  # its own face port
        r = min(r, dist - rv - margin)
    if r < 2.0:
        raise RoutingError(f"no room for a gallery from {start} (clearance {r:.2f} mm)")
    return r


def _work_port(size: str, port_type: str, port_size):
    pt = str(port_type).upper()
    if pt not in _WORK_PORT[size]:
        raise unknown("port type", port_type, _WORK_PORT[size])
    return port_spec(pt, port_size if port_size is not None else _WORK_PORT[size][pt])


@part(
    category="Hydraulics/Valves/ISO 4401",
    name="ISO 4401 subplate",
    standard="ISO 4401 (CETOP RP 121H) mounting surface",
    description="Single-station subplate: ISO 4401 mounting surface on top, side ports A / B / P / T, real cross-drilled galleries, through mounting holes.",
    configurations={
        "CETOP 03, G1/4": dict(size="03", port_type="BSPP"),
        "CETOP 05, M22x1.5": dict(size="05", port_type="ISO6149"),
        "CETOP 07, ORB -12": dict(size="07", port_type="ORB"),
        "CETOP 08, G1": dict(size="08", port_type="BSPP"),
    },
    example={"size": "03", "port_type": "BSPP"},
)
class Subplate(HydraulicPart):
    """ISO 4401 subplate (frame: block bottom on z = 0, the pattern centre
    over the origin; ``seat`` on top).

    Ports: A on -X, B on +X, P on +Y, T on -Y side faces (T1 joins T). Each
    side port's gallery is drilled straight under its face port, which is
    drilled down to meet it. Pilot ports X / Y (sizes 07 / 08) are drilled
    10 mm blind (internal pilot / drain). Estimated: block margins, port
    sizes per ISO 4401 size, gallery height; volume is approximate (the
    cross-drillings overlap).

    Args:
        size: 03, 05, 07 or 08.
        port_type: BSPP, ISO6149, ORB or NPTF.
        port_size: side-port size (default per ISO 4401 size).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, size: OneOf[list(ISO4401_SIZES)] = "03", port_type: OneOf[["BSPP", "ISO6149", "ORB", "NPTF"]] = "BSPP",
                 port_size: Optional[str] = None):  # fmt: skip
        self._init_tracking()
        pat = iso4401(size)
        ps = _work_port(pat["size"], port_type, port_size)
        cx, cy = pattern_centre(pat)
        xs = [v[0] for v in pat["ports"].values()] + [b[1] for b in pat["bolts"]]
        ys = [v[1] for v in pat["ports"].values()] + [b[2] for b in pat["bolts"]]
        m = max(ps.spot_face_d / 2 + 6.0, 12.0)
        x0, x1 = min(xs) - m, max(xs) + m
        y0, y1 = min(ys) - m, max(ys) + m
        sf = ps.spot_face_d
        z_low = sf / 2 + 5.0
        z_high = z_low + sf + 3.0
        H = round(z_high + max(sf / 2, ps.minor / 2) + pat["bolt_depth"] + 4.0, 1)
        self.box(x0 - cx, x1 - cx, y0 - cy, y1 - cy, 0.0, H)
        origin = (-cx, -cy, H)
        face = cut_iso4401_seat(self, pat["size"], origin, port_depth=0.0)
        levels = {}
        for p, (x, y, z, d) in face.items():
            zg = (
                z_low
                if p in ("P", "T", "T1")
                else (z_high if p in ("A", "B") else H - 10.0)
            )
            self.disc(d / 2, zg, H, cx=x, cy=y, cut=True, track=False)
            levels[p] = zg
        r_g = min(v[3] for v in face.values()) / 2
        verticals = [(x, y, d / 2, levels[p]) for p, (x, y, z, d) in face.items()]
        self._galleries(
            face, ps, (x0 - cx, x1 - cx, y0 - cy, y1 - cy), levels, r_g, verticals
        )
        # through mounting holes at the corners (ISO 273 medium for M8)
        for sx, sy in ((x0 - cx + 7, y0 - cy + 7), (x1 - cx - 7, y1 - cy - 7)):
            self.disc(4.5, 0.0, H, cx=sx, cy=sy, cut=True)
        self.size, self.port_spec_, self.height = pat["size"], ps, H
        self.extent = (x1 - x0, y1 - y0, H)
        self.estimated = [
            ESTIMATED_4401,
            "block margins, gallery height; volume approximate (cross-drillings overlap)",
        ]
        self.paint(COLOURS["steel"])

    def _galleries(self, face, ps, box, levels, r_g, verticals):
        xa, xb, ya, yb = box
        sides = {"A": ((xa, None), (-1, 0, 0)), "B": ((xb, None), (1, 0, 0)),
                 "P": ((None, yb), (0, 1, 0)), "T": ((None, ya), (0, -1, 0))}  # fmt: skip
        self.side_ports = {}
        for p, ((fx, fy), n) in sides.items():
            x, y, _, d = face[p]
            z_g = levels[p]
            pos = (fx if fx is not None else x, fy if fy is not None else y, z_g)
            cut_port(self, f"port_{p}", pos, n, ps.port_type, ps.size, x=(0, 0, 1))
            run = abs((x - pos[0]) if fx is not None else (y - pos[1]))
            inward = (-n[0], -n[1])
            r = gallery_radius(
                pos, inward, run, z_g, verticals, min(r_g, ps.passage_d / 2 or r_g)
            )
            self.drill(pos, n, r, run + r, track=False)
            self.side_ports[p] = pos
        if "T1" in face:
            x, y, _, d = face["T1"]
            xt, yt, _, _ = face["T"]
            r = gallery_radius((xt, yt), (1, 0), x - xt, levels["T"], verticals, r_g)
            self.drill((x, y, levels["T"]), (1, 0, 0), r, abs(x - xt), track=False)

    def __bom__(self):
        return bom(self, designation=f"ISO 4401-{self.size} subplate, {self.port_spec_.thread} ports",
                   procurement="make", category="Hydraulics/Valves")  # fmt: skip


@part(
    category="Hydraulics/Valves/ISO 4401",
    name="ISO 4401 manifold block",
    standard="ISO 4401 (CETOP) mounting surfaces",
    description="Multi-station manifold: one ISO 4401 face per station on top, common P / T galleries drilled the full length (P in on the -X end, T out on the +X end), per-station A on the front and B on the back, all cross-drilled.",
    configurations={
        "CETOP 03 x 2, G1/4": dict(size="03", stations=2, port_type="BSPP"),
        "CETOP 03 x 4, ISO 6149": dict(size="03", stations=4, port_type="ISO6149"),
        "CETOP 05 x 3, ORB": dict(size="05", stations=3, port_type="ORB"),
        "CETOP 07 x 2, G3/4": dict(size="07", stations=2, port_type="BSPP"),
    },
    featured=True,
    example={"size": "03", "stations": 3, "port_type": "BSPP"},
)
class ManifoldBlock(HydraulicPart):
    """ISO 4401 manifold block (frame: bottom on z = 0, block from x = 0,
    stations ``pitch`` apart along +X; ``seat_1`` .. ``seat_n`` on top).

    Galleries: P along X at the P port's y, T along X at the T port's y
    (both low), A / B drilled from the front (-Y) / back (+Y) faces under
    their face ports (high), each face port drilled down to its gallery;
    T1 joins T. ``base`` (:class:`~.interfaces.FootPlate`) under the block
    centre. Station pitch = the ISO 4401 minimum surface (the minimum
    centreline distance of two identical surfaces). Estimated: block
    margins and heights, port sizes; volume approximate.

    Args:
        size: 03, 05, 07 or 08.
        stations: number of valve stations (1 .. 10).
        port_type: BSPP, ISO6149, ORB or NPTF.
        port_size: work / supply port size (default per ISO 4401 size).
    """

    MATERIAL: ClassVar[str] = "steel"

    def __init__(self, size: OneOf[list(ISO4401_SIZES)] = "03", stations: Num(min=1, max=10, step=1) = 2,
                 port_type: OneOf[["BSPP", "ISO6149", "ORB", "NPTF"]] = "BSPP", port_size: Optional[str] = None):  # fmt: skip
        self._init_tracking()
        n = int(stations)
        if not 1 <= n <= 10:
            raise ValueError(f"ManifoldBlock: stations {stations!r} outside 1 .. 10")
        pat = iso4401(size)
        ps = _work_port(pat["size"], port_type, port_size)
        pitch = max(
            pat["face"][0],
            ps.spot_face_d + 6.0 + abs(pat["ports"]["B"][0] - pat["ports"]["A"][0]),
        )
        cx, cy = pattern_centre(pat)
        ys = [v[1] for v in pat["ports"].values()] + [b[2] for b in pat["bolts"]]
        m = max(ps.spot_face_d / 2 + 6.0, 12.0)
        y0, y1 = min(ys) - m, max(ys) + m
        sf = ps.spot_face_d
        z_low = sf / 2 + 5.0
        z_high = z_low + sf + 3.0
        H = round(z_high + max(sf / 2, ps.minor / 2) + pat["bolt_depth"] + 4.0, 1)
        L = n * pitch
        self.box(0.0, L, y0 - cy, y1 - cy, 0.0, H)
        r_g = None
        self.faces = []
        for i in range(n):
            ox = (i + 0.5) * pitch - cx
            face = cut_iso4401_seat(
                self, pat["size"], (ox, -cy, H), port_depth=0.0, name=f"seat_{i + 1}"
            )
            r_g = min(v[3] for v in face.values()) / 2 if r_g is None else r_g
            for p, (x, y, z, d) in face.items():
                zg = (
                    z_low
                    if p in ("P", "T", "T1")
                    else (z_high if p in ("A", "B") else H - 10.0)
                )
                self.disc(d / 2, zg, H, cx=x, cy=y, cut=True, track=False)
            self.faces.append(face)
        f0 = self.faces[0]
        rP = min(r_g, ps.passage_d / 2) if ps.passage_d else r_g
        lv = lambda p: (
            z_low
            if p in ("P", "T", "T1")
            else (z_high if p in ("A", "B") else H - 10.0)
        )  # noqa: E731
        verticals = [
            (x, y, d / 2, lv(p)) for f in self.faces for p, (x, y, z, d) in f.items()
        ]
        # common P (in at x = 0) and T (out at x = L)
        cut_port(
            self, "port_P", (0.0, f0["P"][1], z_low), (-1, 0, 0), ps.port_type, ps.size
        )
        self.drill(
            (0.0, f0["P"][1], z_low),
            (-1, 0, 0),
            rP,
            self.faces[-1]["P"][0] + r_g,
            track=False,
        )
        cut_port(
            self, "port_T", (L, f0["T"][1], z_low), (1, 0, 0), ps.port_type, ps.size
        )
        self.drill(
            (L, f0["T"][1], z_low), (1, 0, 0), rP, L - f0["T"][0] + r_g, track=False
        )
        self.station_ports = []
        for i, face in enumerate(self.faces):
            k = i + 1
            ax, ay = face["A"][0], face["A"][1]
            bx, by = face["B"][0], face["B"][1]
            cut_port(
                self,
                f"port_A{k}",
                (ax, y0 - cy, z_high),
                (0, -1, 0),
                ps.port_type,
                ps.size,
                x=(1, 0, 0),
            )
            ra = gallery_radius(
                (ax, y0 - cy), (0, 1), ay - (y0 - cy), z_high, verticals, rP
            )
            self.drill(
                (ax, y0 - cy, z_high), (0, -1, 0), ra, ay - (y0 - cy) + ra, track=False
            )
            cut_port(
                self,
                f"port_B{k}",
                (bx, y1 - cy, z_high),
                (0, 1, 0),
                ps.port_type,
                ps.size,
                x=(1, 0, 0),
            )
            rb = gallery_radius(
                (bx, y1 - cy), (0, -1), (y1 - cy) - by, z_high, verticals, rP
            )
            self.drill(
                (bx, y1 - cy, z_high), (0, 1, 0), rb, (y1 - cy) - by + rb, track=False
            )
            if "T1" in face:
                self.drill(
                    (face["T1"][0], face["T1"][1], z_low),
                    (1, 0, 0),
                    r_g,
                    face["T1"][0] - face["T"][0],
                    track=False,
                )
            self.station_ports.append({"A": f"port_A{k}", "B": f"port_B{k}"})
        # mounting holes through the block ends
        for x in (8.0, L - 8.0):
            self.disc(4.5, 0.0, H, cx=x, cy=0.0, cut=True)
        self.add_interface(
            FootPlate(style="block"),
            self.anchor_at("base", (L / 2, 0.0, 0.0), (0, 0, -1), (1, 0, 0)),
        )
        self.size, self.stations, self.pitch, self.height, self.length = (
            pat["size"],
            n,
            pitch,
            H,
            L,
        )
        self.z_low, self.z_high = z_low, z_high
        self.width = y1 - y0
        self.port_spec_ = ps
        self.estimated = [
            ESTIMATED_4401,
            "block margins and heights; volume approximate (cross-drillings overlap)",
        ]
        self.paint(COLOURS["steel"])

    def __bom__(self):
        return bom(self, designation=f"ISO 4401-{self.size} manifold, {self.stations} stations, {self.port_spec_.thread} ports",
                   procurement="make", category="Hydraulics/Valves")  # fmt: skip


@part(
    category="Hydraulics/Valves/ISO 4401",
    name="Solenoid valve envelope (ISO 4401)",
    standard="ISO 4401 (valve side)",
    description="Keep-out of a directional solenoid valve on an ISO 4401 face: body, one or two solenoid coils with connectors, real fixing-bolt clearance holes and the ValveFace on the pattern origin.",
    configurations={
        "CETOP 03, 4/3 double solenoid": dict(size="03", solenoids=2),
        "CETOP 03, 4/2 single solenoid": dict(size="03", solenoids=1),
        "CETOP 05": dict(size="05", solenoids=2),
        "CETOP 07 pilot-operated": dict(size="07", solenoids=2),
        "CETOP 08 pilot-operated": dict(size="08", solenoids=2),
    },
)
class SolenoidValveEnvelope(HydraulicPart):
    """Valve keep-out (frame: valve bottom on z = 0 with the ISO 4401
    pattern origin F1 at the origin, pattern x / y = part x / y; ``face``
    = :class:`~.interfaces.ValveFace`, +Z down out of the bottom).

    Estimated: body and coil sizes (``ESTIMATED_VALVE``); 07 / 08 add a
    size-03 pilot stage on top. Fixing holes: ISO 273 medium clearance for
    the pattern's bolts.

    Args:
        size: 03, 05, 07 or 08.
        solenoids: 1 (spring-return 4/2) or 2 (4/3 or detented 4/2).
    """

    MATERIAL: ClassVar[str] = "cast iron"

    def __init__(
        self, size: OneOf[list(ISO4401_SIZES)] = "03", solenoids: OneOf[[1, 2]] = 2
    ):
        self._init_tracking()
        pat = iso4401(size)
        cx, cy = pattern_centre(pat)
        bl, bw, bh, sd, sl = _VALVE_ENV[pat["size"]]
        bl = max(bl, pat["face"][0] - 1.0)
        self.box(cx - bl / 2, cx + bl / 2, cy - bw / 2, cy + bw / 2, 0.0, bh)
        zc = bh * (0.55 if pat["size"] in ("03", "05") else 1.0)
        top = bh
        if pat["size"] in ("07", "08"):
            pb, pw, ph = 52.0, 46.0, 52.0
            self.box(cx - pb / 2, cx + pb / 2, cy - pw / 2, cy + pw / 2, bh, bh + ph)
            zc = bh + 0.55 * ph
            top = bh + ph
            hb = pb
        else:
            hb = bl
        n = int(solenoids)
        if n not in (1, 2):
            raise ValueError("solenoids must be 1 or 2")
        for side in [1, -1] if n == 2 else [1]:
            x = cx + side * hb / 2
            self.tube(sd / 2, 0.0, 0.0, sl, pos=(x, cy, zc), axis=(side, 0, 0))
            # DIN EN 175301-803 connector block on the coil
            xc = x + side * 0.6 * sl
            self.box(xc - 14, xc + 14, cy - 14, cy + 14, zc + sd / 2, zc + sd / 2 + 22)
        for bname, x, y, thread in pat["bolts"]:
            spec = thread_spec(thread)
            self.disc(spec.major / 2 + 0.5, 0.0, bh, cx=x, cy=y, cut=True)
        self.add_interface(ValveFace(standard="ISO 4401", size=pat["size"]),
                           self.anchor_at("face", (0, 0, 0), (0, 0, -1), (1, 0, 0)))  # fmt: skip
        self.size, self.solenoids, self.height = pat["size"], n, top
        self.estimated = [ESTIMATED_VALVE]
        self.paint(COLOURS["envelope"])

    def __bom__(self):
        return bom(self, designation=f"Directional valve ISO 4401-{self.size}, {self.solenoids} solenoid(s) (keep-out)",
                   category="Hydraulics/Valves")  # fmt: skip
