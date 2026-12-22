"""A complete, flyable 5 in FPV quad in one line: ``FPVQuad("5in")``.

Every part is a real SKU (fluids / aero map 3.5, ``[Sn]``):

* frame — TBS Source One V5 (226 mm, 6 mm arms) [S95]: :func:`add_frame`;
* motors x 4 — T-Motor F60 Pro V 2207.5 [S32][S99] (:class:`BrushlessMotor`);
* props x 4 — HQ 5 x 4.3 x 3 V1S, CW / CCW, 13.2 x 7.1 mm hub [S23][S101];
* stack — SpeedyBee F405 V4 + BLS 55A, capacitor, XT60 pigtail [S96][S97];
* camera — Caddx Ratel 2 on the side plates at ``camera_tilt`` [S98];
* VTX — TBS Unify Pro32 HV under the top plate + Foxeer Lollipop 4 Plus in
  a TPU mount on a rear standoff [S102][S103];
* receiver — RadioMaster RP1 ELRS, T antenna in two zip-tie tubes on the
  rear standoffs, a V up and back [S104];
* battery — Tattu R-Line V3 6S 1300 on a pad with two straps [S45].

Everything is placed by ``connect`` between anchors; the only numbers this
module derives are lead lengths (the XT60 pigtail meets the pack's XT60,
the motor leads run to the frame body).
"""

from __future__ import annotations

import math
from typing import Dict, Optional

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.library import OneOf
from cadbuildr.robotics._library import assembly

from .brushless import BrushlessMotor, brushless_spec
from .drones import (
    BatteryPad,
    BatteryStrap,
    AntennaMount,
    add_frame,
    frame_levels,
    frame_spec,
)

__all__ = ["FPVQuad", "QUAD_BUILDS", "quad_build"]

#: Named builds: class -> the SKU of every part.
QUAD_BUILDS: Dict[str, Dict] = {
    "5in": dict(
        frame="tbs-source-one-v5",
        motor="tmotor-f60-pro-v",
        prop="hq-5x4.3x3",
        prop_hub=(13.2, 7.1),  # HQ V1S hub OD x height [S101]
        prop_color="#7fd34e",  # HQ "light green"
        stack="speedybee-f405-v4-55a",
        camera="caddx-ratel-2",
        vtx="tbs-unify-pro32-hv",
        antenna="foxeer-lollipop-4-plus-mmcx",
        receiver="radiomaster-rp1",
        battery="tattu-r-line-v3-6s-1300",
    ),
}

#: Battery centre ahead of the frame centre (drawn; a common setup).
BATTERY_FORWARD = 6.0

#: Build steps, in assembly order (``FPVQuad(upto=...)``).
STEPS = ("frame", "motors", "props", "stack", "radios", "battery")


def quad_build(name: str = "5in", **overrides) -> Dict:
    """A named build's SKUs, with any of them overridden."""
    if name not in QUAD_BUILDS:
        raise KeyError(f"Unknown quad build {name!r}; known: {sorted(QUAD_BUILDS)}")
    b = dict(QUAD_BUILDS[name])
    for k, v in overrides.items():
        if k not in b:
            raise KeyError(f"{k!r} is not a part of a quad build ({sorted(b)})")
        if v is not None:
            b[k] = v
    return b


@assembly(
    category="Drones",
    name="FPV quad, complete (real parts)",
    configurations={
        "5 in freestyle": dict(build="5in"),
        "5 in, EMAX motors": dict(build="5in", motor="emax-eco-ii-2207"),
        "Frame + motors only": dict(build="5in", upto="motors"),
    },
)
class FPVQuad(Assembly):
    """A complete 5 in FPV quad built from real parts (:data:`QUAD_BUILDS`).

    Args:
        build: named build (``"5in"``).
        motor: :data:`~cadbuildr.robotics.brushless.BRUSHLESS` key override.
        battery: LiPo SKU override (``cadbuildr.electronics.fpv.LIPOS``).
        camera_tilt: camera uptilt, degrees (25 is a freestyle default).
        upto: stop after this build step (``frame``, ``motors``, ``props``,
            ``stack``, ``radios``, ``battery``): the demo's build-up frames.
        battery_x: battery centre ahead of the frame centre, mm (packs sit
            slightly forward to balance the rear VTX / antenna; the pack
            stays inside the motor-to-motor rectangle).
    """

    def __init__(
        self,
        build: OneOf[list(QUAD_BUILDS)] = "5in",
        motor: Optional[str] = None,
        battery: Optional[str] = None,
        camera_tilt: float = 25.0,
        upto: OneOf[list(STEPS)] = "battery",
        battery_x: float = BATTERY_FORWARD,
    ):
        from cadbuildr.electronics.fpv import (
            LEAD_BACK_EST,
            FlightStack,
            LipoPack,
            LollipopAntenna,
            MicroCamera,
            Receiver,
            RxAntennaTube,
            VideoTransmitter,
            lipo_spec,
        )
        from cadbuildr.fluids import Propeller  # lazy: fluids depends on robotics

        if upto not in STEPS:
            raise KeyError(f"upto must be one of {STEPS}, got {upto!r}")
        last = STEPS.index(upto)
        b = quad_build(build, motor=motor, battery=battery)
        f = frame_spec(b["frame"])
        lv = frame_levels(b["frame"])
        fr = add_frame(self, b["frame"], camera_tilt, pad_x=battery_x)
        self.frame_parts, self.build_ = fr, b

        # motors: leads run from the base rim to the frame body (r = 40)
        ms = brushless_spec(b["motor"])
        R = f["wheelbase"] / 2.0
        lead = R - ms["base_d_EST"] / 2.0 + 1.5 - 40.0
        hub_d, hub_h = b["prop_hub"]
        self.motors, self.props = [], []
        if last >= STEPS.index("motors"):
            for k, arm in enumerate(fr["arms"]):
                m = BrushlessMotor(
                    b["motor"],
                    arm_t=f["arm_t"],
                    lead_length=lead,
                    prop_hub_h=hub_h if last >= STEPS.index("props") else 0,
                )
                self.connect(m.interface("mount"), arm.interface("motor"))
                self.motors.append(m)
        # diagonal pairs turn the same way; props in
        rotation = ("ccw", "cw", "ccw", "cw")
        if last >= STEPS.index("props"):
            for k, m in enumerate(self.motors):
                p = Propeller.from_sku(
                    b["prop"], rotation=rotation[k], hub_d=hub_d, hub_h=hub_h
                )
                p.paint(b["prop_color"])
                self.connect(
                    p.interface("bore"),
                    m.interface("prop_shaft"),
                    offset=0.0,
                    angle=math.radians(30.0 * k),
                )
                self.props.append(p)

        # battery geometry decides where the XT60 pigtail must end
        L, W, H = lipo_spec(b["battery"])["size"]
        pad_t = 3.2
        if last >= STEPS.index("stack"):
            # longer leads for a forward pack: the XT60 stays behind the plate
            lead_back = LEAD_BACK_EST + battery_x
            probe = LipoPack(b["battery"], lead_back=lead_back)
            lead_x, lead_z = probe.lead_end  # pack frame
            lead_x += battery_x  # frame
            bat_bottom = lv["top"] + pad_t
            mouth_z = bat_bottom + lead_z - 21.6  # XT60 body length [battery map S88]
            pig_back = mouth_z - 21.6
            stack = FlightStack(b["stack"])  # levels for the lead start
            pad_x, pad_z = stack.pad_lead
            stack = FlightStack(
                b["stack"],
                pigtail_run=pad_x - lead_x,
                pigtail_rise=(pig_back - lv["deck"]) - pad_z,
            )
            self.connect(stack.interface("bottom"), fr["middle"].interface("stack"))
            self._stack_screws(fr, stack, lv)
            self.stack = stack
        if last >= STEPS.index("radios"):
            cam = MicroCamera(b["camera"])
            self.connect(
                cam.interface("side_left"),
                fr["cam_plates"]["left"].interface("camera_neg"),
            )
            vtx = VideoTransmitter(b["vtx"])
            self.connect(vtx.interface("back"), fr["top"].interface("vtx"))
            mount = AntennaMount(standoff_y=f["standoffs_EST"][-1][1])
            self.connect(mount.interface("bottom"), fr["top"].interface("antenna"))
            ant = LollipopAntenna(b["antenna"])
            self.connect(ant.interface("mount"), mount.interface("antenna"))
            rx = Receiver(b["receiver"])
            self.connect(rx.interface("back"), fr["middle"].interface("rx"))
            self.rx_tubes = []
            for i in range(2):  # on the rear standoffs, a V up and back
                tube = RxAntennaTube(b["receiver"])
                self.connect(
                    tube.interface("base"), fr["top"].interface(f"rx_tube_{i}")
                )
                self.rx_tubes.append(tube)
            self.camera, self.vtx, self.receiver = cam, vtx, rx
            self.vtx_antenna, self.antenna_mount = ant, mount
        if last >= STEPS.index("battery"):
            pad = BatteryPad((L + 1.0, W - 2.0), pad_t)
            self.connect(pad.interface("bottom"), fr["top"].interface("pad"))
            pack = LipoPack(b["battery"], lead_back=lead_back)
            self.connect(pack.interface("bottom"), pad.interface("top"))
            for i in range(2):
                strap = BatteryStrap(W, H, pad_t, f["top_t"])
                self.connect(strap.interface("base"), fr["top"].interface(f"strap_{i}"))
            self.battery = pack
        self.step, self.battery_x = upto, float(battery_x)
        self.wheelbase = f["wheelbase"]

    def _stack_screws(self, fr, stack, lv) -> None:
        """Four M3 cap screws from under the bottom plate up through the
        stack, the shortest stocked length that reaches its top nut."""
        from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import (
            DIN912Screw,
        )

        need = lv["deck"] + stack.screw_top
        length = next(Lm for Lm in (20, 25, 30, 35, 40) if Lm >= need - 1.0)
        for i in range(4):
            sc = DIN912Screw("M3", length, with_thread=False)
            sc.paint("#202020")
            self.connect(
                sc.interface("head_seat"), fr["bottom"].interface(f"stack_screw_{i}")
            )
        self.stack_screw_length = length
