"""Sensor modules and their mounts: HC-SR04 ultrasonic ranger, camera module.

Board frame: PCB on ``z = 0..1.6``, long side along X, the sensing side up
(+Z). ``face`` -> ``SensorFace(model)`` is the sensing side at the board
centre (+Z), the face that lands on a bracket.
"""

from __future__ import annotations

from typing import ClassVar, Dict

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole
from cadbuildr.foundation.library import Num, OneOf
from cadbuildr.robotics._library import part

from ._geom import box, cylinder_z, hole_z, rounded_box
from .interfaces import SensorFace, SensorMount

__all__ = ["CAMERAS", "CAMERA_PURCHASE", "CameraModule", "HCSR04", "SensorMountBracket"]

PCB_BLUE = "#1d5fa8"
METAL = "#c9ccd1"
PRINTED = "#f2a01e"


@part(category="Sensors", name="HC-SR04 ultrasonic sensor")
class HCSR04(Part):
    """HC-SR04 ultrasonic distance sensor: 45 x 20 board, two 16 mm
    transducers 26 mm apart, four corner holes, 4-pin header.

    Source: HC-SR04 drawing (45 x 20 x 1.6 board, 16 mm transducers 12 mm
    tall, 1.8 mm holes on 42 x 17). Estimated: crystal and header positions.

    Interfaces: ``face`` SensorFace(HC-SR04) on the transducer side of the
    board (it lands on the back of a bracket plate, the transducers poke through).
    """

    def __init__(self):
        t = 1.6
        box(self, 0.0, 0.0, 45.0, 20.0, 0.0, t)
        for x, y in ((-21.0, -8.5), (21.0, -8.5), (-21.0, 8.5), (21.0, 8.5)):
            hole_z(self, x, y, 1.8, 0.0, t)
        for x in (-13.0, 13.0):
            cylinder_z(self, x, 0.0, 16.0, t - 0.01, t + 12.0)
            cylinder_z(self, x, 0.0, 12.0, t + 12.0, t + 12.3)
        box(self, 0.0, 6.5, 10.0, 3.5, t - 0.01, t + 3.0)  # crystal
        box(self, 0.0, -10.0 - 3.0, 10.2, 2.5, -2.5, 0.01)  # header body
        for i in range(4):
            box(self, -3.81 + i * 2.54, -10.0 - 6.0, 0.64, 6.0, -1.6, -0.96)
        self.paint(PCB_BLUE)
        face = self.add_anchor(make_anchor("face", (0.0, 0.0, t)))
        self.add_interface(SensorFace(model="HC-SR04"), face)
        self.add_anchor(make_anchor("back", (0.0, 0.0, 0.0), z_down=True))


CAMERAS: Dict[str, Dict] = {
    # board w x h, lens barrel d x len, hole pitch (x, y), hole d
    "OV2640 module": dict(
        w=32.0, h=32.0, lens_d=8.0, lens_l=6.0, px=28.0, py=28.0, hole_d=2.2
    ),
    "ESP32-CAM": dict(
        w=27.0, h=40.5, lens_d=8.0, lens_l=5.0, px=0.0, py=0.0, hole_d=0.0
    ),
    "Pi Camera v2": dict(
        w=25.0, h=23.86, lens_d=8.5, lens_l=4.0, px=21.0, py=12.5, hole_d=2.2
    ),
    # OV5647 "Pi Zero" camera (Arducam / Waveshare RPi Zero v1.3 class) with
    # the 22-pin 0.5 mm Zero FPC: Raspberry Pi camera v1.3 board outline
    # (25 x 24, holes 21 x 12.5, 2.2 mm), 8.5 mm M12-less lens block.
    "Pi Zero camera OV5647": dict(
        w=25.0, h=24.0, lens_d=8.0, lens_l=4.5, px=21.0, py=12.5, hole_d=2.2
    ),
}

# Where to buy (cadbuildr-bom BomInfo mappings; USD list price 2026-12-09).
CAMERA_PURCHASE: Dict[str, Dict] = {
    "Pi Camera v2": dict(
        part_number="SC0023",
        designation="Raspberry Pi Camera Module v2 (IMX219, 8 MP)",
        vendor="Adafruit",
        sku="3099",
        url="https://www.adafruit.com/product/3099",
        unit_cost=None,
        mass_g=3.0,
    ),
    "Pi Zero camera OV5647": dict(
        part_number="OV5647-ZERO",
        designation="OV5647 5 MP camera for Pi Zero (22-pin 0.5 mm FPC)",
        vendor="Waveshare",
        url="https://www.waveshare.com/rpi-zero-v1.3-camera.htm",
        unit_cost=13.99,
        mass_g=10.0,
    ),
}


@part(category="Sensors", name="Camera module")
class CameraModule(Part):
    """Small camera board with a lens barrel (OV2640, ESP32-CAM, Pi Camera v2).

    Source: Raspberry Pi Camera v2 drawing (25 x 23.86, holes 21 x 12.5);
    ESP32-CAM 27 x 40.5; Pi Zero OV5647 camera: the v1.3 board (25 x 24,
    same holes; Waveshare RPi Zero v1.3 camera,
    https://www.waveshare.com/rpi-zero-v1.3-camera.htm, 10 g with cable). Estimated: OV2640 module outline and holes, lens
    barrel sizes.

    Args:
        model: camera board (outline, lens, hole pattern from ``CAMERAS``).
    """

    TABLE: ClassVar[Dict] = CAMERAS

    def __init__(self, model: OneOf[CAMERAS] = "Pi Camera v2"):
        if model not in self.TABLE:
            raise KeyError(f"Unknown camera {model!r}; known: {sorted(self.TABLE)}")
        c = self.TABLE[model]
        t = 1.2
        rounded_box(self, 0.0, 0.0, c["w"], c["h"], 1.0, 0.0, t)
        ly = c["h"] / 2.0 - c["w"] / 2.0 if model == "ESP32-CAM" else 0.0
        box(self, 0.0, ly, c["lens_d"] + 0.5, c["lens_d"] + 0.5, t - 0.01, t + 1.5)
        cylinder_z(self, 0.0, ly, c["lens_d"], t + 1.5, t + 1.5 + c["lens_l"])
        if c["hole_d"]:
            for sx in (-1, 1):
                for sy in (-1, 1):
                    hole_z(
                        self,
                        sx * c["px"] / 2.0,
                        sy * c["py"] / 2.0,
                        c["hole_d"],
                        0.0,
                        t,
                    )
        self.paint("#1f7a3a" if model == "Pi Camera v2" else "#202020")
        self.model = model
        face = self.add_anchor(make_anchor("face", (0.0, 0.0, t)))
        self.add_interface(SensorFace(model=model), face)
        self.add_anchor(make_anchor("back", (0.0, 0.0, 0.0), z_down=True))

    def __bom__(self) -> Dict:
        p = CAMERA_PURCHASE.get(self.model)
        if p is None:
            return {
                "part_number": self.model,
                "procurement": "buy",
                "category": "Sensors/Cameras",
            }
        vendor = {
            "vendor": p["vendor"],
            "sku": p.get("sku", p["part_number"]),
            "url": p["url"],
        }
        out = {
            "part_number": p["part_number"],
            "designation": p["designation"],
            "procurement": "buy",
            "category": "Sensors/Cameras",
            "mass_kg": p["mass_g"] / 1000.0,
            "mass_source": "catalog",
            "vendors": [vendor],
        }
        if p["unit_cost"] is not None:
            vendor.update(unit_cost=p["unit_cost"], currency="USD")
            out.update(unit_cost=p["unit_cost"], currency="USD")
        return out


SENSOR_WINDOWS: Dict[str, Dict] = {
    "HC-SR04": dict(w=50.0, h=24.0, windows=((-13.0, 16.6), (13.0, 16.6)), below=19.5),
    "Pi Camera v2": dict(w=30.0, h=28.0, windows=((0.0, 9.5),), below=14.0),
    "OV2640 module": dict(w=36.0, h=36.0, windows=((0.0, 9.0),), below=18.0),
}


@part(
    category="Sensors",
    name="Sensor mount bracket",
    configurations={
        "HC-SR04 bumper": dict(model="HC-SR04"),
        "Pi camera": dict(model="Pi Camera v2"),
    },
)
class SensorMountBracket(Part):
    """L-bracket that stands a sensor upright on a deck: a foot with two M3
    holes and a front plate with windows for the sensor to look through.

    Frame: foot on ``z = 0..thickness`` (``base`` PlaneFace underneath, M3
    ``base_1..2``); front plate on ``x = 0..thickness`` rising to the sensor;
    ``sensor`` SensorMount on the plate's back face (+X side of the plate
    faces forward, the board sits behind it).

    Args:
        model: sensor the windows and the mount are made for.
        thickness: sheet thickness.
        lift: height of the sensor centre above the deck (0 = just clear of it).
    """

    TABLE: ClassVar[Dict] = SENSOR_WINDOWS

    def __init__(
        self,
        model: OneOf[SENSOR_WINDOWS] = "HC-SR04",
        thickness: Num(min=1.5, max=5, step=0.5) = 2.5,
        lift: Num(min=0, max=80, step=1) = 0,
    ):
        if model not in self.TABLE:
            raise KeyError(f"Unknown sensor {model!r}; known: {sorted(self.TABLE)}")
        m = self.TABLE[model]
        t = float(thickness)
        # auto: the lowest point of the board (header pins) clears the deck
        lift = float(lift) or max(m["h"] / 2.0, m["below"]) + t + 1.0
        if lift < m["h"] / 2.0 + t:
            raise ValueError(
                f"lift {lift} puts the {model} into the deck (min {m['h'] / 2 + t})"
            )
        top = lift + m["h"] / 2.0
        foot = 16.0
        box(self, -foot / 2.0 + t, 0.0, foot, m["w"], 0.0, t)
        box(self, 0.0, top / 2.0, m["w"], top, 0.0, t, plane="yz")
        for y_c, d in m["windows"]:
            hole_z(self, y_c, lift, d, 0.0, t, plane="yz")
        holes = [(-foot / 2.0 + t, -m["w"] / 4.0), (-foot / 2.0 + t, m["w"] / 4.0)]
        for x, y in holes:
            hole_z(self, x, y, 3.2, 0.0, t)
        self.paint(PRINTED)
        self.model = model
        base = self.add_anchor(make_anchor("base", (0.0, 0.0, 0.0), z_down=True))
        self.add_interface(PlaneFace(name="base"), base)
        for i, (x, y) in enumerate(holes, start=1):
            a = self.add_anchor(make_anchor(f"base_{i}", (x, y, t)))
            self.add_interface(
                ScrewHole(size="M3", depth=t, drilled=True), a, group="base"
            )
        s = self.add_anchor(
            make_anchor(
                "sensor",
                (0.0, 0.0, lift),
                z_axis=(-1.0, 0.0, 0.0),
                x_axis=(0.0, 1.0, 0.0),
            )
        )
        self.add_interface(SensorMount(model=model), s)
