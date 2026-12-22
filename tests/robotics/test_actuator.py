"""The vendor-neutral actuator contract (robotics.actuator)."""

import math

import pytest
from cadbuildr.foundation.dag_utils import show_dag

from cadbuildr.robotics import (
    ActuatorSpec,
    BoltCircle,
    DynamixelX330,
    FlangePlate,
    STS3215,
    actuator_spec,
    is_actuator,
)


def test_bolt_circle_key_and_points():
    c = BoltCircle(26.0, 6, "M3", depth=6.0)
    assert c.key == "6xM3@PCD26"
    assert c.is_thread and c.drill_d == 2.5 and c.clearance_d == 3.4
    pts = c.points()
    assert len(pts) == 6
    assert all(math.isclose(math.hypot(x, y), 13.0) for x, y in pts)
    thru = BoltCircle(74.0, 8, "3.4")
    assert thru.key == "8xD3.4@PCD74" and not thru.is_thread and thru.drill_d == 3.4


def test_bolt_circle_rejects_nonsense():
    with pytest.raises(ValueError):
        BoltCircle(26.0, 0, "M3")
    with pytest.raises(ValueError):
        BoltCircle(26.0, 4, "bogus")


@pytest.mark.parametrize("cls", [STS3215, DynamixelX330], ids=lambda c: c.__name__)
def test_servos_follow_the_actuator_contract(cls):
    assert is_actuator(cls)
    spec = actuator_spec(cls)
    assert isinstance(spec, ActuatorSpec) and spec.output is not None
    servo = cls()
    names = {i.anchor.name.value for i in servo.interfaces}
    assert {"actuator_output", "actuator_mount", "output"} <= names
    kinds = {i.type.value for i in servo.interfaces}
    assert {"ActuatorOutput", "ActuatorMount", "ServoOutput"} <= kinds


def test_dynamixel_horn_holes_match_its_output_pattern():
    out = DynamixelX330.ACTUATOR.output
    assert out.key == "4xM2@PCD11.3137"
    pts = sorted((round(x, 6), round(y, 6)) for x, y in out.points())
    assert pts == [(-4.0, -4.0), (-4.0, 4.0), (4.0, -4.0), (4.0, 4.0)]


def test_not_an_actuator():
    assert not is_actuator(object())
    with pytest.raises(TypeError):
        actuator_spec(object())


@pytest.mark.parametrize("seat", ["output", "mount"])
def test_flange_plate_builds_with_a_seat(seat):
    plate = FlangePlate(pcd=26, count=6, thread="M3", bore=10, seat=seat)
    assert show_dag(plate)["DAG"]
    (iface,) = [i for i in plate.interfaces if i.anchor.name.value == "seat"]
    assert iface.type.value == ("OutputSeat" if seat == "output" else "MountSeat")
    with pytest.raises(ValueError):
        FlangePlate(seat="side")
