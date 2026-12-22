"""Multirotor outrunners and quad frames: catalogue numbers from their
published sources."""

import math

import pytest

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.dag_utils import show_dag

from cadbuildr.robotics import (
    OUTRUNNERS,
    OutrunnerMotor,
    QuadFrame,
    UnknownMotorValue,
    outrunner_spec,
    pattern_holes,
)


def _clean(obj):
    return [c for c in show_dag(obj).get("checks", []) if c["severity"] != "info"]


def test_outrunner_catalogue_rows():
    m = OutrunnerMotor("2207")
    # T-Motor F60 Pro V: 26.8 x 31.7, 4 mm shaft, 5 mm prop mount [S32]
    assert (m.bell_d, m.height, m.shaft_d, m.prop_mount_d) == (26.8, 31.7, 4.0, 5.0)
    assert m.prop_thread == "M5"  # [S31]
    assert {p[1] for p in m.patterns} == {16.0, 19.0}  # [S30][S31]
    assert outrunner_spec("2807")["patterns"] == (("cross", 19.0, "M3", 4),)  # [S33]
    assert OUTRUNNERS["0802"]["bell_d"] == 10.55  # [S35]
    assert _clean(m) == []
    # cross pattern: opposite holes `size` apart
    holes = pattern_holes(("cross", 16.0, "M3", 4))
    assert math.dist(holes[0], holes[2]) == pytest.approx(16.0)


def test_outrunner_unknown_body_needs_an_input():
    with pytest.raises(UnknownMotorValue, match="bell_d"):
        OutrunnerMotor("1404")
    assert OutrunnerMotor("1404", bell_d=18, height=16).bell_d == 18
    with pytest.raises(UnknownMotorValue, match="prop_mount_d"):
        OutrunnerMotor("2306", bell_d=28, height=32)
    with pytest.raises(KeyError):
        outrunner_spec("9999")


@pytest.mark.parametrize(
    "cls,wb,t,stacks",
    [
        ("5in", 220.0, 5.0, ("30.5x30.5", "20x20")),
        ("3in", 125.0, 3.0, ("20x20",)),
        ("4in", 170.0, 3.0, ("20x20",)),
    ],
)
def test_quad_frame_classes(cls, wb, t, stacks):
    f = QuadFrame(cls)
    assert (f.wheelbase, f.arm_t, f.stacks) == (wb, t, stacks)  # [S28][S29]
    assert f.adjacent == pytest.approx(wb * math.sin(math.pi / 4))
    assert f.tip_gap > 0
    assert f.rotation == ("ccw", "cw", "ccw", "cw")
    assert _clean(f) == []
    # motor pads on the diagonals, wheelbase apart
    (x0, y0), (x2, y2) = f.motor_positions[0], f.motor_positions[2]
    assert math.hypot(x0 - x2, y0 - y2) == pytest.approx(wb)


def test_quad_frame_unknowns_and_overlap():
    with pytest.raises(UnknownMotorValue, match="arm_t"):
        QuadFrame("7in")
    assert QuadFrame("7in", arm_t=6).wheelbase == 290.0
    with pytest.raises(UnknownMotorValue, match="M1.4"):
        QuadFrame("2in")  # 0802/1103 M1.4: no ISO 273 row
    QuadFrame("2in", motor_hole_d=1.6)
    with pytest.raises(UnknownMotorValue, match="overlap"):
        QuadFrame("5in", prop_d=7 * 25.4)


def test_motor_mounts_on_frame_pads():
    class Quad(Assembly):
        def __init__(self):
            frame = QuadFrame("5in")
            self.ground(frame)
            for k in range(4):
                self.connect(
                    OutrunnerMotor("2207").interface("mount"),
                    frame.interface(f"motor_{k}"),
                )

    assert _clean(Quad()) == []
