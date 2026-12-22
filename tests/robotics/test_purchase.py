"""Purchase data of the bought robot parts (servos, cameras) for cadbuildr-bom."""

import pytest

from cadbuildr.robotics import BusServo, CameraModule, HobbyServo
from cadbuildr.robotics.sensors import CAMERAS


@pytest.mark.parametrize(
    "make,pn,price",
    [
        (lambda: BusServo("STS3215"), "STS3215", 20.0),
        (lambda: HobbyServo("SG90"), "SG90", 5.95),
    ],
)
def test_servo_bom_lines(make, pn, price):
    info = make().__bom__()
    assert info["procurement"] == "buy" and pn in info["part_number"]
    v = info["vendors"][0]
    assert v["unit_cost"] == pytest.approx(price) and v["url"].startswith("https://")
    assert info["mass_kg"] > 0


def test_pi_zero_camera_row_and_bom():
    assert "Pi Zero camera OV5647" in CAMERAS
    info = CameraModule("Pi Zero camera OV5647").__bom__()
    assert info["vendors"][0]["unit_cost"] == pytest.approx(13.99)


def test_sts3215_output_offset_and_bus_anchors():
    s = BusServo("STS3215")
    assert s.shaft_dx == 12.5  # 10.11 mm from the output end of the 45.2 case
    names = {a.name.value for a in s.anchors}
    assert {"bus_1", "bus_2", "idler", "output"} <= names


@pytest.mark.parametrize(
    "kind,thickness,center", [("drive", 5.05, 3.2), ("idler", 3.1, 6.1)]
)
def test_feetech_disc_horns(kind, thickness, center):
    from cadbuildr.robotics import FeetechHorn

    h = FeetechHorn(kind)
    assert h.thickness == pytest.approx(thickness) and h.diameter == 20.0
    names = {a.name.value for a in h.anchors}
    assert {"hole_1", "hole_2", "hole_3", "hole_4", "face"} <= names
    assert ("spline" in names) == (kind == "drive")
    assert h.__bom__()["exclude"] is True


def test_sts3215_case_and_seated_horn_heights():
    from cadbuildr.robotics import FeetechHorn

    s = BusServo("STS3215")
    assert s.spec["body_h"] == 35.7
    drive = FeetechHorn("drive")
    seat = drive.anchors[[a.name.value for a in drive.anchors].index("spline")]
    # horn bottom = output anchor - spline depth; face = bottom + thickness
    face_z = s.shaft_top - seat.frame.position[2] + drive.thickness
    assert face_z == pytest.approx(35.7 + 1.95)
    names = {a.name.value for a in s.anchors}
    assert {f"case_screw_{k}" for k in range(1, 5)} <= names
    assert {f"case_screw_bottom_{k}" for k in range(1, 5)} <= names
    idler = next(a for a in s.anchors if a.name.value == "idler")
    # idler horn (3.1 thick) seated on the anchor: face 0.8 inside the bottom
    assert idler.frame.position[2] - FeetechHorn("idler").thickness == pytest.approx(
        0.8
    )


def test_sts3215_nothing_proud_of_the_case_sides():
    import numpy as np
    from cadbuildr.foundation.interference import estimate_part_extents

    s = BusServo("STS3215")
    c = np.array([c for b in estimate_part_extents(s).boxes for c in b.corners()])
    size = c.max(axis=0) - c.min(axis=0)
    assert size[0] == pytest.approx(45.2, abs=0.05) and size[1] == pytest.approx(
        24.7, abs=0.05
    )
    bus = next(a for a in s.anchors if a.name.value == "bus_1")
    assert bus.frame.position[0] == pytest.approx(-45.2 / 2)
