"""Multirotor frames: a quad X frame sized by its class.

Every number is from a published source (``[Sn]`` keys):

* frame class -> wheelbase (motor-to-motor diagonal) range and motor sizes
  [S28]; the default wheelbase is the middle of the range (derived);
* arm thickness (carbon): 5 in >= 5 mm, 3-4 in 3-4 mm, 2 in 2-2.5 mm,
  plates 2-3 mm [S29]; the default is the low end of each range;
* motor pads: both base patterns of the class's motors as radial slots
  (16 -> 19 for 22xx-28xx, 9 -> 12 for 14xx) [S30][S31][S33];
* stack (FC / ESC) holes: 30.5 x 30.5 (M3), 20 x 20 (M2 or M3 with
  grommets), 25.5 x 25.5 whoop AIO (M2) [S29][S41][S42][S43]. Frame holes
  are ISO 273 clearance holes from ``cadbuildr.stdlib`` (M3 normal 3.4,
  M2 2.4);
* prop clearance: on an X quad the adjacent motors are ``wheelbase x
  sin 45`` apart, so the props must be smaller than that; the tip gap
  itself has no sourced figure (map 3.1), so :attr:`QuadFrame.tip_gap`
  is reported, not checked against a number.

Classes without a sourced arm thickness (6 in, 7 in) need ``arm_t``.

Frame: body plate centred on the origin, ``z = 0..plate_t``; arms on the
diagonals (+X forward between motors 0 and 3); motor pads on the top of
the arm ends, interfaces ``motor_0..3`` (``PlaneFace``, +Z up) for an
:class:`OutrunnerMotor` ``mount``; ``stack`` (``PlaneFace``, +Z up) on the
plate centre. Motor ``k`` sits at ``45 + 90 k`` degrees; diagonal pairs
(0, 2) and (1, 3) turn the same way, so :attr:`QuadFrame.rotation` gives
``ccw`` for 0 / 2 and ``cw`` for 1 / 3 ("props in" is the usual default,
a CADbuildr choice).
"""

from __future__ import annotations

import math
from typing import Dict, Literal, Optional, Tuple

from cadbuildr.foundation import Assembly, Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole
from cadbuildr.foundation.library import OneOf
from cadbuildr.robotics._library import assembly, part

from ._geom import box, cylinder_z, hole_z, polygon_z, slot_z
from .motors import UnknownMotorValue, outrunner_spec, pattern_holes

__all__ = ["FRAME_CLASSES", "QuadFrame", "STACKS", "clearance_d"]

CARBON = "#2f3136"

#: Frame classes [S28] (wheelbase mm, prop inch, motor sizes) + arm
#: thickness range [S29] (None: no sourced figure) + default motor and stacks.
FRAME_CLASSES: Dict[str, Dict] = {
    "2in": dict(
        wheelbase=(80, 100),
        prop_in=2.0,
        motors=("0802", "1103"),
        arm_t=(2.0, 2.5),
        motor="1103",
        stacks=(),
    ),
    "3in": dict(
        wheelbase=(110, 140),
        prop_in=3.0,
        motors=("1103", "1404"),
        arm_t=(3.0, 4.0),
        motor="1404",
        stacks=("20x20",),
    ),
    "3.5in": dict(
        wheelbase=(140, 160),
        prop_in=3.5,
        motors=("1404",),
        arm_t=(3.0, 4.0),
        motor="1404",
        stacks=("20x20",),
    ),
    "4in": dict(
        wheelbase=(160, 180),
        prop_in=4.0,
        motors=("1404",),
        arm_t=(3.0, 4.0),
        motor="1404",
        stacks=("20x20",),
    ),
    "5in": dict(
        wheelbase=(210, 230),
        prop_in=5.0,
        motors=("2207", "2306"),
        arm_t=(5.0, 6.0),
        motor="2207",
        stacks=("30.5x30.5", "20x20"),
    ),
    "6in": dict(
        wheelbase=(240, 260),
        prop_in=6.0,
        motors=("2306",),
        arm_t=None,
        motor="2306",
        stacks=("30.5x30.5", "20x20"),
    ),
    "7in": dict(
        wheelbase=(280, 300),
        prop_in=7.0,
        motors=("2807",),
        arm_t=None,
        motor="2807",
        stacks=("30.5x30.5", "20x20"),
    ),
}
#: Classes whose every default is sourced: the library widget's choices
#: (2 in needs ``motor_hole_d`` for M1.4, 6 / 7 in need ``arm_t``).
FRAME_CLASSES_COMPLETE = ["3in", "3.5in", "4in", "5in"]
#: Plate thickness range [S29]; default the low end.
PLATE_T = (2.0, 3.0)
#: Stack patterns: side, screw [S29][S41][S42][S43].
STACKS: Dict[str, Tuple[float, str]] = {
    "30.5x30.5": (30.5, "M3"),
    "20x20": (20.0, "M3"),  # M2 or M3 with grommets: the M3 hole takes both
    "25.5x25.5": (25.5, "M2"),
}


def clearance_d(screw: str) -> float:
    """ISO 273 normal clearance hole (stdlib); M1.4 is not in the table."""
    try:
        from cadbuildr.stdlib.standards.threads import clearance_diameter

        return clearance_diameter(screw)
    except (KeyError, ValueError) as exc:
        raise UnknownMotorValue(
            f"no ISO 273 clearance for {screw} in cadbuildr.stdlib: pass motor_hole_d"
        ) from exc


@part(
    category="Drones",
    name="Quad X frame",
    configurations={
        "5 in freestyle (220 mm, 2207)": dict(class_="5in"),
        "3 in (125 mm, 1404)": dict(class_="3in"),
    },
)
class QuadFrame(Part):
    """Quadcopter X frame by class: wheelbase, arm thickness, dual-pattern
    motor slots for the class's motors and FC / ESC stack holes.

    Args:
        class_: frame class (prop size), "5in" etc.
        wheelbase: motor-to-motor diagonal (default: middle of the class range).
        arm_t: arm / pad thickness (default: low end of the class range).
        motor: outrunner size the pads are cut for (default: the class's).
        motor_hole_d: override the motor screw clearance (needed for M1.4).
        prop_d: propeller diameter for the clearance check (default: class inches).
    """

    def __init__(
        self,
        class_: OneOf[FRAME_CLASSES_COMPLETE] = "5in",
        wheelbase: Optional[float] = None,
        arm_t: Optional[float] = None,
        motor: Optional[str] = None,
        motor_hole_d: Optional[float] = None,
        prop_d: Optional[float] = None,
    ):
        if class_ not in FRAME_CLASSES:
            raise KeyError(
                f"Unknown frame class {class_!r}; known: {sorted(FRAME_CLASSES)}"
            )
        cls = FRAME_CLASSES[class_]
        lo, hi = cls["wheelbase"]
        wb = float(wheelbase) if wheelbase is not None else (lo + hi) / 2.0
        if arm_t is None:
            if cls["arm_t"] is None:
                raise UnknownMotorValue(
                    f"{class_}: arm thickness has no sourced figure (map 3.1); pass arm_t"
                )
            arm_t = cls["arm_t"][0]
        t = float(arm_t)
        spec = outrunner_spec(motor or cls["motor"])
        pats = spec["patterns"]
        hole = (
            float(motor_hole_d) if motor_hole_d is not None else clearance_d(pats[0][2])
        )
        r_max = max(p[1] for p in pats) / 2.0
        r_min = min(p[1] for p in pats) / 2.0
        # pad / arm width: the pattern plus the slot plus a 2 mm wall each
        # side (layout choice, not sourced)
        pad_d = 2 * r_max + hole + 4.0
        if spec["bell_d"]:
            pad_d = max(pad_d, spec["bell_d"])
        arm_w = 2 * r_max + hole + 4.0
        stacks = cls["stacks"]
        side = max([STACKS[s][0] for s in stacks] + [2 * r_max]) + 12.0  # layout choice
        box(self, 0.0, 0.0, side, side, 0.0, t)
        R = wb / 2.0
        self.motor_positions = []
        for k in range(4):
            a = math.radians(45 + 90 * k)
            x, y = R * math.cos(a), R * math.sin(a)
            nx, ny = -math.sin(a) * arm_w / 2, math.cos(a) * arm_w / 2
            polygon_z(
                self, [(nx, ny), (x + nx, y + ny), (x - nx, y - ny), (-nx, -ny)], 0.0, t
            )
            cylinder_z(self, x, y, pad_d, 0.0, t)
            # radial slots from the smallest to the largest pattern on each
            # hole axis (the 16 -> 19 slots of 5 in frames)
            for px, py in pattern_holes(pats[0]):
                u = math.hypot(px, py)
                ux, uy = px / u, py / u
                slot_z(
                    self,
                    x + ux * r_min,
                    y + uy * r_min,
                    x + ux * r_max,
                    y + uy * r_max,
                    hole,
                    0.0,
                    t,
                )
            self.motor_positions.append((x, y))
            pad = self.add_anchor(make_anchor(f"motor_{k}", (x, y, t)))
            self.add_interface(PlaneFace(name="motor_pad"), pad)
        for name in stacks:
            s, screw = STACKS[name]
            for sx in (-1, 1):
                for sy in (-1, 1):
                    hole_z(self, sx * s / 2, sy * s / 2, clearance_d(screw), 0.0, t)
        self.add_interface(
            PlaneFace(name="stack"),
            self.add_anchor(make_anchor("stack", (0.0, 0.0, t))),
        )
        self.paint(CARBON)
        self.class_, self.wheelbase, self.arm_t = class_, wb, t
        self.motor, self.stacks, self.pad_d = spec["size"], stacks, pad_d
        self.prop_d = float(prop_d) if prop_d is not None else cls["prop_in"] * 25.4
        #: adjacent motor spacing on an X quad (derived)
        self.adjacent = wb * math.sin(math.radians(45))
        #: prop tip-to-tip gap between adjacent props
        self.tip_gap = self.adjacent - self.prop_d
        if self.tip_gap <= 0:
            raise UnknownMotorValue(
                f"{self.prop_d:.0f} mm props overlap on a {wb:.0f} mm wheelbase "
                f"(adjacent motors {self.adjacent:.0f} mm apart): smaller props or a wider frame"
            )
        self.rotation = ("ccw", "cw", "ccw", "cw")


# --------------------------------------------------------------------------- #
# Real freestyle frames (map 3.5): plates, arms, standoffs, camera cage
# --------------------------------------------------------------------------- #

ALU_RED = "#c0392b"
TPU_ORANGE = "#e8772e"
PAD_GREY = "#3d4046"
STRAP_BLACK = "#1e1f22"
SCREW_BLACK = "#202020"

#: Real frame kits. Published: wheelbase, arm / plate / camera-plate
#: thicknesses, standoff heights and OD, camera width, stack patterns, max
#: prop, screw kit [S95]. ``*_EST`` = drawn from product photos (TBS does
#: not publish plate outlines here), named so.
FREESTYLE_FRAMES: Dict[str, Dict] = {
    "tbs-source-one-v5": dict(
        name="TBS Source One V5 5in",
        wheelbase=226.0,  # [S95]
        arm_t=6.0,  # [S95]
        bottom_t=2.5,  # [S95]
        middle_t=2.0,  # [S95]
        top_t=2.0,  # [S95]
        cam_plate_t=2.0,  # [S95]
        standoff_h=30.0,  # 30 mm front / 22 mm rear in the kit [S95]: drawn 30 all round
        standoff_d=5.0,  # [S95]
        camera_w=19.0,  # micro camera [S95]
        stacks=("30.5x30.5", "20x20"),  # [S95]
        max_prop_in=5.2,  # [S95]
        mass_g=118.0,  # [S95]
        screws=dict(standoff=("M3", 10), arm=("M3", 12)),  # kit list [S95]
        body_len_EST=120.0,
        body_w_EST=38.0,
        wing_w_EST=52.0,
        top_len_EST=112.0,
        arm_root_r_EST=16.0,
        arm_w_EST=(16.0, 11.0),  # root, tip
        pad_d_EST=29.0,
        standoffs_EST=((52.0, 16.0), (30.0, 16.0), (-30.0, 16.0), (-52.0, 16.0)),
        camera_x_EST=51.0,
        camera_z_EST=15.0,  # above the middle plate
    ),
}
FREESTYLE_FRAME_SKUS = list(FREESTYLE_FRAMES)

#: Battery-strap slot x on the top plate (pad centred): clear of the
#: standoff holes at x = +-30 and the 18 mm slots (drawn).
STRAP_X = (-16.0, 14.0)
#: RX antenna tubes (drawn, a common build): zip tie 3 mm under the top
#: plate on each rear standoff, leaning back RX_TUBE_LEAN from vertical and
#: splayed RX_TUBE_SPLAY out of the frame's plane of symmetry (a V seen
#: from behind).
RX_TUBE_DROP = 3.0
RX_TUBE_LEAN = 35.0
RX_TUBE_SPLAY = 50.0


def _orthonormal(x, z):
    """``x`` made perpendicular to ``z`` (Gram-Schmidt), normalised."""
    d = sum(a * b for a, b in zip(x, z))
    v = [a - d * b for a, b in zip(x, z)]
    n = math.sqrt(sum(a * a for a in v))
    return tuple(a / n for a in v)


def frame_spec(sku: str) -> Dict:
    """Catalogue row of a real frame; ``KeyError`` lists the known kits."""
    if sku not in FREESTYLE_FRAMES:
        raise KeyError(f"Unknown frame {sku!r}; known: {sorted(FREESTYLE_FRAMES)}")
    return dict(FREESTYLE_FRAMES[sku], sku=sku)


def frame_levels(sku: str) -> Dict[str, float]:
    """Z levels of the frame (frame origin: bottom plate underside, centre)."""
    f = frame_spec(sku)
    arms0 = f["bottom_t"]
    mid0 = arms0 + f["arm_t"]
    mid1 = mid0 + f["middle_t"]
    top0 = mid1 + f["standoff_h"]
    return dict(
        arms=arms0, middle=mid0, deck=mid1, top_under=top0, top=top0 + f["top_t"]
    )


def _arm_dirs():
    return [math.radians(45 + 90 * k) for k in range(4)]


def _wing_outline(f: Dict) -> list:
    """Bottom / middle plate: a body with wider wings where the arms clamp."""
    L, w, ww = f["body_len_EST"] / 2, f["body_w_EST"] / 2, f["wing_w_EST"] / 2
    half = [
        (L, w - 3.0),
        (L - 3.0, w),
        (40.0, w),
        (34.0, ww),
        (10.0, ww),
        (6.0, w),
        (-6.0, w),
        (-10.0, ww),
        (-34.0, ww),
        (-40.0, w),
        (-L + 3.0, w),
        (-L, w - 3.0),
    ]
    return half + [(x, -y) for x, y in reversed(half)]


def _arm_clamp_holes(f: Dict) -> list:
    r0 = f["arm_root_r_EST"]
    return [
        (r * math.cos(a), r * math.sin(a))
        for a in _arm_dirs()
        for r in (r0 + 5.0, r0 + 13.0)
    ]


@part(
    category="Drones/Frame parts",
    name="Frame plate",
    configurations={
        "Source One V5 bottom": dict(sku="tbs-source-one-v5", which="bottom"),
        "Source One V5 top": dict(sku="tbs-source-one-v5", which="top"),
    },
)
class FramePlate(Part):
    """A carbon plate of a real frame (:data:`FREESTYLE_FRAMES`): ``bottom``
    (2.5 mm, arms clamp on it), ``middle`` (over the arms, the stack sits on
    it) or ``top`` (battery deck: strap slots, lightening cut-outs).

    Plate frame: underside on ``z = 0``, +X forward. Anchors: ``arm_k`` on
    the bottom plate (arm roots, +X radial), ``stack`` / ``rx`` on the
    middle plate, ``cam_left`` / ``cam_right`` on the middle plate (camera
    side plates), ``pad`` / ``strap_0..1`` / ``antenna`` on the top plate,
    ``vtx`` and ``rx_tube_0/1`` (RX antenna tubes on the rear standoffs)
    under it.

    Args:
        sku: frame kit.
        which: ``bottom``, ``middle`` or ``top``.
        strap_x: x of the two battery-strap slots (top plate); they must
            stay clear of the standoff holes.
        pad_x: battery pad centre on the top plate (forward bias > 0).
    """

    def __init__(
        self,
        sku: OneOf[FREESTYLE_FRAME_SKUS] = "tbs-source-one-v5",
        which: Literal["bottom", "middle", "top"] = "bottom",
        strap_x: Tuple[float, float] = STRAP_X,
        pad_x: float = 0.0,
    ):
        f = frame_spec(sku)
        t = f[f"{which}_t"]
        m3 = clearance_d("M3")
        if which == "top":
            polygon_z(
                self,
                _chamfer_rect(f["top_len_EST"], f["body_w_EST"], 4.0),
                0.0,
                t,
            )
            for sx in strap_x:
                for sy in (-1, 1):
                    slot_z(self, sx - 9.0, sy * 14.5, sx + 9.0, sy * 14.5, 3.2, 0.0, t)
            # lightening windows between the straps
            slot_z(self, -5.0, 0.0, 5.0, 0.0, 9.0, 0.0, t)
            slot_z(self, 33.0, 0.0, 44.0, 0.0, 8.0, 0.0, t)
        else:
            polygon_z(self, _wing_outline(f), 0.0, t)
            for x, y in _arm_clamp_holes(f):
                hole_z(self, x, y, m3, 0.0, t)
            for name in f["stacks"]:
                s, screw = STACKS[name]
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        hole_z(self, sx * s / 2, sy * s / 2, clearance_d(screw), 0.0, t)
            if which == "bottom":
                # battery-lead and wire pass-through windows
                slot_z(self, -45.0, 0.0, -30.0, 0.0, 10.0, 0.0, t)
                slot_z(self, 30.0, 0.0, 42.0, 0.0, 10.0, 0.0, t)
        if which in ("middle", "top"):
            for sx, sy in f["standoffs_EST"]:
                for s in (-1, 1):
                    hole_z(self, sx, s * sy, m3, 0.0, t)
        self.paint(CARBON)
        if which == "bottom":
            s30 = STACKS[f["stacks"][0]][0] / 2
            for i, (x, y) in enumerate(
                ((s30, s30), (-s30, s30), (-s30, -s30), (s30, -s30))
            ):
                self.add_interface(
                    ScrewHole(size="M3", depth=t, drilled=True),
                    self.add_anchor(
                        make_anchor(f"stack_screw_{i}", (x, y, 0.0), z_down=True)
                    ),
                )
            r0 = f["arm_root_r_EST"]
            for k, a in enumerate(_arm_dirs()):
                c, s = math.cos(a), math.sin(a)
                self.add_interface(
                    PlaneFace(name="arm_root"),
                    self.add_anchor(
                        make_anchor(
                            f"arm_{k}",
                            (r0 * c, r0 * s, t),
                            z_axis=(0.0, 0.0, 1.0),
                            x_axis=(c, s, 0.0),
                        )
                    ),
                )
        elif which == "middle":
            for name, pos in (("stack", (0.0, 0.0, t)), ("rx", (-46.0, 0.0, t))):
                self.add_interface(
                    PlaneFace(name=name), self.add_anchor(make_anchor(name, pos))
                )
            half = f["camera_w"] / 2 + f["cam_plate_t"] / 2
            for name, y in (("cam_left", half), ("cam_right", -half)):
                self.add_interface(
                    PlaneFace(name="cam_plate"),
                    self.add_anchor(make_anchor(name, (f["camera_x_EST"], y, t))),
                )
            for i, (x, y) in enumerate(_arm_clamp_holes(f)):
                self.add_interface(
                    ScrewHole(size="M3", depth=t, drilled=True),
                    self.add_anchor(
                        make_anchor(f"arm_screw_{i}", (x, y, t), z_axis=(0.0, 0.0, 1.0))
                    ),
                )
            for i, (sx, sy) in enumerate(_standoff_points(f)):
                self.add_interface(
                    PlaneFace(name="standoff"),
                    self.add_anchor(make_anchor(f"standoff_{i}", (sx, sy, t))),
                )
        else:
            self.add_interface(
                PlaneFace(name="battery_pad"),
                self.add_anchor(make_anchor("pad", (float(pad_x), 0.0, t))),
            )
            for i, sx in enumerate(strap_x):
                self.add_interface(
                    PlaneFace(name="strap"),
                    self.add_anchor(make_anchor(f"strap_{i}", (sx, 0.0, t))),
                )
            rx_, ry_ = f["standoffs_EST"][-1]
            # VTX antenna mount: clamped under both rear standoff screws,
            # centred, so the antenna stays between the rear props
            self.add_interface(
                PlaneFace(name="antenna_mount"),
                self.add_anchor(make_anchor("antenna", (rx_, 0.0, t))),
            )
            # RX antenna tubes: zip-tied to the rear standoffs just under
            # the plate (above the prop plane), up / back / out in a V
            th, ph = math.radians(RX_TUBE_LEAN), math.radians(RX_TUBE_SPLAY)
            for i, s in enumerate((1.0, -1.0)):
                z_ax = (
                    -math.sin(th) * math.cos(ph),
                    s * math.sin(th) * math.sin(ph),
                    math.cos(th),
                )
                x_ax = (math.cos(th), 0.0, math.sin(th) * math.cos(ph))
                x_ax = _orthonormal(x_ax, z_ax)
                self.add_interface(
                    PlaneFace(name="tube_base"),
                    self.add_anchor(
                        make_anchor(
                            f"rx_tube_{i}",
                            (rx_ - f["standoff_d"] / 2 - 1.5, s * ry_, -RX_TUBE_DROP),
                            z_axis=z_ax,
                            x_axis=x_ax,
                        )
                    ),
                )
            self.add_interface(
                PlaneFace(name="vtx"),
                self.add_anchor(make_anchor("vtx", (-36.5, 0.0, 0.0), z_down=True)),
            )
            for i, (sx, sy) in enumerate(_standoff_points(f)):
                self.add_interface(
                    PlaneFace(name="standoff_top"),
                    self.add_anchor(
                        make_anchor(f"standoff_{i}", (sx, sy, 0.0), z_down=True)
                    ),
                )
                self.add_interface(
                    ScrewHole(size="M3", depth=t, drilled=True),
                    self.add_anchor(
                        make_anchor(f"screw_{i}", (sx, sy, t), z_axis=(0.0, 0.0, 1.0))
                    ),
                )
        self.which, self.thickness, self.sku = which, t, sku


def _standoff_points(f: Dict) -> list:
    return [(sx, s * sy) for sx, sy in f["standoffs_EST"] for s in (1, -1)]


def _chamfer_rect(L: float, w: float, c: float) -> list:
    x, y = L / 2, w / 2
    return [
        (x - c, -y),
        (x, -y + c),
        (x, y - c),
        (x - c, y),
        (-x + c, y),
        (-x, y - c),
        (-x, -y + c),
        (-x + c, -y),
    ]


@part(
    category="Drones/Frame parts",
    name="Frame arm",
    configurations={"Source One V5 arm": dict(sku="tbs-source-one-v5")},
)
class FrameArm(Part):
    """A separate tapered carbon arm of a real frame: root clamped between
    the bottom and middle plates (two M3 holes), a lightening slot, the
    round motor pad with 16 -> 19 mm M3 slots on the arm's axes and the
    circlip clearance hole.

    Arm frame: root end at the origin, the arm along +X, ``z = 0..arm_t``.
    Anchors: ``root`` (underside, on a bottom-plate ``arm_k``), ``motor``
    (pad top, +X outward, for a motor ``mount``). (RX antenna tubes go on
    the rear standoffs, not on the arms: on a 5 in arm they would stand in
    the prop disc.)

    Args:
        sku: frame kit.
    """

    def __init__(self, sku: OneOf[FREESTYLE_FRAME_SKUS] = "tbs-source-one-v5"):
        f = frame_spec(sku)
        t = f["arm_t"]
        L = f["wheelbase"] / 2.0 - f["arm_root_r_EST"]
        w0, w1 = f["arm_w_EST"]
        polygon_z(
            self,
            [(-4.0, -w0 / 2), (L - 12.0, -w1 / 2), (L - 12.0, w1 / 2), (-4.0, w0 / 2)],
            0.0,
            t,
        )
        cylinder_z(self, L, 0.0, f["pad_d_EST"], 0.0, t)
        m3 = clearance_d("M3")
        for x in (5.0, 13.0):
            hole_z(self, x, 0.0, m3, 0.0, t)
        slot_z(self, 26.0, 0.0, L - 30.0, 0.0, 4.5, 0.0, t)
        hole_z(self, L, 0.0, 7.0, 0.0, t)
        for ux, uy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
            slot_z(self, L + ux * 8.0, uy * 8.0, L + ux * 9.5, uy * 9.5, m3, 0.0, t)
        self.paint(CARBON)
        self.add_interface(
            PlaneFace(name="arm_root"),
            self.add_anchor(make_anchor("root", (0.0, 0.0, 0.0), z_down=True)),
        )
        self.add_interface(
            PlaneFace(name="motor_pad"),
            self.add_anchor(make_anchor("motor", (L, 0.0, t))),
        )
        self.length, self.thickness = L, t


@part(category="Drones/Frame parts", name="Round standoff")
class RoundStandoff(Part):
    """Anodised aluminium M3 standoff, round (``d`` OD), tapped both ends.
    ``bottom`` (-Z) on a plate, ``top`` (+Z) under the next plate.

    Args:
        length: plate spacing.
        d: outside diameter (5 mm on the Source One V5 [S95]).
    """

    def __init__(self, length: float = 30.0, d: float = 5.0, color: str = ALU_RED):
        cylinder_z(self, 0.0, 0.0, d, 0.0, length)
        hole_z(self, 0.0, 0.0, 2.5, 0.0, length)
        self.paint(color)
        self.add_interface(
            PlaneFace(name="standoff"),
            self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True)),
        )
        self.add_interface(
            PlaneFace(name="standoff_top"),
            self.add_anchor(make_anchor("top", (0.0, 0.0, float(length)))),
        )
        self.length = float(length)


@part(category="Drones/Frame parts", name="Camera side plate")
class CameraSidePlate(Part):
    """Carbon side plate of the camera cage: stands on the middle plate,
    reaches the top plate, holds the camera's M2 side screw at the camera
    centre with an arc slot around it for the tilt. Plate frame: its
    bottom-centre on the origin, +X forward, thickness along Y (centred).

    Anchors: ``base`` (-Z) on a middle-plate ``cam_left`` / ``cam_right``;
    ``camera_pos`` / ``camera_neg`` on the +Y / -Y faces at the camera
    centre, X along the camera's optical axis (tilted up ``tilt``).

    Args:
        sku: frame kit.
        tilt: camera uptilt in degrees.
    """

    def __init__(
        self, sku: OneOf[FREESTYLE_FRAME_SKUS] = "tbs-source-one-v5", tilt: float = 25.0
    ):
        f = frame_spec(sku)
        h = f["standoff_h"]
        t = f["cam_plate_t"]
        cz = f["camera_z_EST"]
        # outline in XZ (xz sketches extrude -Y: symmetric bounds)
        pts = [
            (-11.0, 0.0),
            (9.0, 0.0),
            (13.0, 6.0),
            (13.0, h - 8.0),
            (6.0, h),
            (-11.0, h),
        ]
        polygon_z(self, pts, -t / 2, t / 2, plane="xz")
        hole_z(self, 0.0, cz, 2.2, -t / 2, t / 2, plane="xz")
        # tilt arc slot (a row of overlapping round cuts)
        for k in range(7):
            a = math.radians(-60 + 20 * k)
            hole_z(
                self,
                -7.0 * math.cos(a) * 0 + 7.0 * math.sin(a),
                cz - 7.0 * math.cos(a),
                1.8,
                -t / 2,
                t / 2,
                plane="xz",
            )
        self.paint(CARBON)
        self.add_interface(
            PlaneFace(name="cam_plate"),
            self.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True)),
        )
        a = math.radians(float(tilt))
        ax = (math.cos(a), 0.0, math.sin(a))
        for name, y in (("camera_pos", t / 2), ("camera_neg", -t / 2)):
            self.add_interface(
                PlaneFace(name="camera_side"),
                self.add_anchor(
                    make_anchor(
                        name,
                        (0.0, y, cz),
                        z_axis=(0.0, 1.0 if y > 0 else -1.0, 0.0),
                        x_axis=ax,
                    )
                ),
            )
        self.tilt = float(tilt)


@part(category="Drones/Frame parts", name="Battery pad")
class BatteryPad(Part):
    """Rubber anti-slip battery pad on the top plate, clear of the standoff
    screw heads (3.2 mm: an M3 cap head is 3 mm). ``bottom`` / ``top``.

    Args:
        size: pad length x width.
    """

    def __init__(self, size: Tuple[float, float] = (76.0, 36.0), t: float = 3.2):
        L, W = size
        polygon_z(self, _chamfer_rect(L, W, 3.0), 0.0, t)
        for x in (-30.0, 30.0):
            for y in (-16.0, 16.0):
                hole_z(self, x, y, 6.2, 0.0, t)
        self.paint(PAD_GREY)
        self.add_interface(
            PlaneFace(name="battery_pad"),
            self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True)),
        )
        self.add_interface(
            PlaneFace(name="pack_bottom"),
            self.add_anchor(make_anchor("top", (0.0, 0.0, t))),
        )
        self.thickness = t


@part(category="Drones/Frame parts", name="Battery strap")
class BatteryStrap(Part):
    """A 20 mm hook-and-loop strap around a pack of ``width`` x ``height``
    sitting ``lift`` above the plate (the pad): up the sides, over the top,
    through the plate slots and under it. Strap frame: plate top at
    ``z = 0``, the strap across Y, ``base`` (-Z).

    Args:
        width: pack width (Y).
        height: pack height.
        lift: pad thickness under the pack.
        plate_t: plate thickness (the strap passes under it).
        band: strap width (X).
    """

    def __init__(
        self,
        width: float = 38.0,
        height: float = 38.0,
        lift: float = 3.2,
        plate_t: float = 2.0,
        band: float = 20.0,
    ):
        th = 1.4
        y1 = width / 2 + th / 2
        z1 = lift + height + th / 2
        ys = 14.5  # plate slots (FramePlate top)
        zb = -plate_t - th / 2
        # centre line of the loop in YZ: under the plate, up the slots, out
        # to the pack's sides, over the top (yz sketches extrude +X)
        line = [
            (-ys, zb),
            (ys, zb),
            (ys, 0.0),
            (y1, lift + 3.0),
            (y1, z1 - 3.0),
            (y1 - 3.0, z1),
            (-y1 + 3.0, z1),
            (-y1, z1 - 3.0),
            (-y1, lift + 3.0),
            (-ys, 0.0),
            (-ys, zb),
        ]
        for (ya, za), (yb, zb_) in zip(line[:-1], line[1:]):
            dy, dz = yb - ya, zb_ - za
            n = math.hypot(dy, dz)
            ny, nz = -dz / n * th / 2, dy / n * th / 2
            ey, ez = dy / n * th / 2, dz / n * th / 2  # overlap the joints
            quad = [
                (ya - ey + ny, za - ez + nz),
                (yb + ey + ny, zb_ + ez + nz),
                (yb + ey - ny, zb_ + ez - nz),
                (ya - ey - ny, za - ez - nz),
            ]
            polygon_z(self, quad, -band / 2, band / 2, plane="yz")
        self.paint(STRAP_BLACK)
        self.add_interface(
            PlaneFace(name="strap"),
            self.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True)),
        )


@part(category="Drones/Frame parts", name="Antenna mount (TPU)")
class AntennaMount(Part):
    """Printed TPU antenna mount clamped under both rear standoff screws: a
    bar over the two screw heads, a fork reaching ``reach`` mm back around
    the XT60 (which hangs on the centre line) and a boss on the centre line
    leaning back ``tilt`` degrees that grips the VTX antenna's stem
    (``antenna``, +Z up the antenna). Centred, the antenna stays between
    the rear props' discs. Mount frame: on the top plate at the rear
    standoffs' x, centred, +X forward (``bottom``, -Z).

    Args:
        tilt: antenna lean back from vertical, degrees.
        reach: boss behind the standoff line, mm (past the XT60).
        standoff_y: half-spacing of the rear standoffs.
    """

    def __init__(
        self, tilt: float = 20.0, reach: float = 22.0, standoff_y: float = 16.0
    ):
        from cadbuildr.foundation import Circle, Extrusion, Point, Sketch, anchor_plane

        h, yo = 3.0, float(standoff_y)
        r = float(reach)
        polygon_z(
            self,
            [(-5.0, -yo - 5.0), (5.0, -yo - 5.0), (5.0, yo + 5.0), (-5.0, yo + 5.0)],
            0.0,
            h,
        )
        for sy in (-1.0, 1.0):  # fork prongs around the XT60
            polygon_z(
                self,
                [
                    (-4.0, sy * 10.0),
                    (-4.0, sy * 14.0),
                    (-r - 4.0, sy * 14.0),
                    (-r - 4.0, sy * 10.0),
                ],
                0.0,
                h,
            )
        polygon_z(
            self,
            [(-r + 4.0, -14.0), (-r + 4.0, 14.0), (-r - 4.0, 14.0), (-r - 4.0, -14.0)],
            0.0,
            h,
        )
        for sy in (-1.0, 1.0):
            hole_z(self, 0.0, sy * yo, 6.0, 0.0, h)  # screw head pockets
        a = math.radians(float(tilt))
        axis = (-math.sin(a), 0.0, math.cos(a))
        boss = self.add_anchor(
            make_anchor("boss", (-r, 0.0, 1.0), z_axis=axis, x_axis=(0.0, 1.0, 0.0))
        )
        s = Sketch(anchor_plane(boss))
        self.add_operation(
            Extrusion(Circle(Point(s, 0.0, 0.0), 3.5), end=14.0, start=0.0)
        )
        s2 = Sketch(anchor_plane(boss))
        self.add_operation(
            Extrusion(Circle(Point(s2, 0.0, 0.0), 1.8), end=14.1, start=2.0, cut=True)
        )
        self.paint(TPU_ORANGE)
        self.add_interface(
            PlaneFace(name="antenna_mount"),
            self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True)),
        )
        top = (-r + 12.0 * axis[0], 0.0, 1.0 + 12.0 * axis[2])
        self.add_interface(
            PlaneFace(name="antenna_grip"),
            self.add_anchor(
                make_anchor("antenna", top, z_axis=axis, x_axis=(0.0, 1.0, 0.0))
            ),
        )
        self.tilt, self.reach = float(tilt), r


def add_frame(
    asm,
    sku: str,
    camera_tilt: float = 25.0,
    strap_x=None,
    pad_x: float = 0.0,
) -> Dict:
    """Add a real frame kit's parts to ``asm`` (bottom plate grounded at the
    origin), all joined by connect: arms, middle plate, standoffs, top
    plate, camera side plates, arm and standoff screws. Returns the parts
    by role, so a build can connect its electronics to them."""
    from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw

    f = frame_spec(sku)
    lv = frame_levels(sku)
    bottom = FramePlate(sku, "bottom")
    asm.ground(bottom)
    arms = []
    for k in range(4):
        arm = FrameArm(sku)
        asm.connect(arm.interface("root"), bottom.interface(f"arm_{k}"))
        arms.append(arm)
    middle = FramePlate(sku, "middle")
    middle.add_interface(
        PlaneFace(name="arm_root"),
        middle.add_anchor(make_anchor("under", (0.0, 0.0, 0.0), z_down=True)),
    )
    # the middle plate lies on the arms: on arm 0's top face at its root
    arm0 = arms[0]
    a0 = _arm_dirs()[0]
    r0 = f["arm_root_r_EST"]
    arm0.add_interface(
        PlaneFace(name="arm_root"),
        arm0.add_anchor(
            make_anchor(
                "deck",
                (-r0, 0.0, f["arm_t"]),
                z_axis=(0.0, 0.0, 1.0),
                x_axis=(math.cos(-a0), math.sin(-a0), 0.0),
            )
        ),
    )
    asm.connect(middle.interface("under"), arm0.interface("deck"))
    standoffs = []
    pts = _standoff_points(f)
    for i in range(len(pts)):
        so = RoundStandoff(f["standoff_h"], f["standoff_d"])
        asm.connect(so.interface("bottom"), middle.interface(f"standoff_{i}"))
        standoffs.append(so)
    if strap_x is None:
        strap_x = STRAP_X  # slots are fixed by the standoffs, not the pack
    top = FramePlate(sku, "top", strap_x=strap_x, pad_x=pad_x)
    asm.connect(top.interface("standoff_0"), standoffs[0].interface("top"))
    plates = {}
    for name, face in (("left", "camera_neg"), ("right", "camera_pos")):
        cp = CameraSidePlate(sku, camera_tilt)
        asm.connect(cp.interface("base"), middle.interface(f"cam_{name}"))
        plates[name] = cp
    screws = []
    size, length = f["screws"]["standoff"]
    for i in range(len(pts)):
        sc = DIN912Screw(size, length, with_thread=False)
        sc.paint(SCREW_BLACK)
        asm.connect(sc.interface("head_seat"), top.interface(f"screw_{i}"))
        screws.append(sc)
    size, length = f["screws"]["arm"]
    for i in range(len(_arm_clamp_holes(f))):
        sc = DIN912Screw(size, length, with_thread=False)
        sc.paint(SCREW_BLACK)
        asm.connect(sc.interface("head_seat"), middle.interface(f"arm_screw_{i}"))
        screws.append(sc)
    return dict(
        bottom=bottom,
        arms=arms,
        middle=middle,
        top=top,
        standoffs=standoffs,
        cam_plates=plates,
        screws=screws,
        levels=lv,
        spec=f,
    )


@assembly(
    category="Drones",
    name="Freestyle frame kit (real SKU)",
    configurations={"TBS Source One V5": dict(sku="tbs-source-one-v5")},
)
class FreestyleFrame(Assembly):
    """A real 5 in freestyle frame kit, assembled (:func:`add_frame`):
    bottom plate, four arms, middle plate, eight round standoffs, top plate,
    camera side plates and the standoff screws.

    Args:
        sku: :data:`FREESTYLE_FRAMES` key.
        camera_tilt: camera plate angle, degrees.
    """

    def __init__(
        self,
        sku: OneOf[FREESTYLE_FRAME_SKUS] = "tbs-source-one-v5",
        camera_tilt: float = 25.0,
    ):
        parts = add_frame(self, sku, camera_tilt)
        self.parts = parts
        self.sku, self.spec = sku, parts["spec"]
        self.wheelbase = parts["spec"]["wheelbase"]
