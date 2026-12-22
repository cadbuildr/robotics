"""Every catalog part builds a DAG, the manifest is clean, dimensions follow
the tables, and bad inputs fail loudly."""

import json

import pytest

import cadbuildr.robotics as r
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.library import get_manifest
from cadbuildr.foundation.library.evaluate import evaluate
from cadbuildr.foundation.math_utils import tf_relative_to_frame
from cadbuildr.robotics._geom import aabb

PARTS = [
    r.drones.FramePlate,
    r.drones.FrameArm,
    r.drones.RoundStandoff,
    r.drones.CameraSidePlate,
    r.drones.BatteryPad,
    r.drones.BatteryStrap,
    r.drones.AntennaMount,
    r.HobbyServo,
    r.BusServo,
    r.STS3215,
    r.DynamixelX330,
    r.RCReceiver,
    r.ReceiverPack,
    r.ServoHorn,
    r.FeetechHorn,
    r.ServoMountPlate,
    r.ServoBracket,
    r.HornBracket,
    r.UBracket,
    r.FlangePlate,
    r.HCSR04,
    r.CameraModule,
    r.SensorMountBracket,
    r.TTMotor,
    r.N20Motor,
    r.Gearmotor37D,
    r.OutrunnerMotor,
    r.QuadFrame,
    r.MotorMountBracket,
    r.Wheel,
    r.OmniWheel,
    r.MecanumWheel,
    r.CasterBall,
    r.ChassisPlate,
    r.ServoLink,
    r.FemurLink,
    r.CurvedFootLink,
    r.ClawPalm,
    r.ClawJaw,
    r.QuadrupedBody,
    r.HexapodBody,
]
ASSEMBLIES = [
    r.BrushlessMotor,
    r.FreestyleFrame,
    r.FPVQuad,
    r.PanTilt,
    r.Leg2DoF,
    r.Leg3DoF,
    r.RobotCar,
    r.ClawGripper,
    r.Quadruped,
    r.Hexapod,
]


def _local(part, anchor):
    t, _ = tf_relative_to_frame(part.anchor(anchor).frame, part.frame)
    return t


@pytest.mark.parametrize("cls", PARTS, ids=lambda c: c.__name__)
def test_part_builds(cls):
    assert show_dag(cls())["DAG"]


def test_manifest_lists_everything_with_a_toolbar():
    m = get_manifest("cadbuildr.robotics")
    # the root manifest also lists the sub-libraries' items (robotics.<sub>:)
    ids = {i["cls"] for i in m["items"] if i["id"].startswith("robotics:")}
    assert {c.__name__ for c in PARTS + ASSEMBLIES} == ids
    assert m["toolbar"]["tab"] == "Robotics"
    in_toolbar = {
        i.split(":", 1)[1] for s in m["toolbar"]["sections"] for i in s["items"]
    }
    assert in_toolbar == ids
    assert m["toolbar"]["sections"][0]["label"] == "Robots"


def test_every_configuration_evaluates():
    m = get_manifest("cadbuildr.robotics")
    for item in m["items"]:
        if item["kind"] != "part":
            continue
        for conf in item.get("configurations", []):
            res = evaluate({"item": item["id"], "inputs": conf["values"]})
            assert res["ok"], (item["id"], conf["name"], res)


@pytest.mark.parametrize("model", sorted(r.SERVOS))
def test_servo_follows_its_table(model):
    s = r.HobbyServo(model=model)
    spec = r.SERVOS[model]
    lo, hi = aabb(s)
    assert hi[0] == pytest.approx(spec["ear_span"] / 2.0, abs=0.01)  # -X has the cable
    assert lo[0] < -spec["ear_span"] / 2.0
    assert hi[1] - lo[1] == pytest.approx(spec["body_w"], abs=0.01)
    out = _local(s, "output")
    assert out[0] == pytest.approx(spec["shaft_dx"])
    assert out[2] == pytest.approx(
        spec["body_h"] + spec["boss_h"] + r.SPLINES[spec["spline"]]["shaft_h"]
    )
    n = 4 if spec.get("ear_hole_dy") else 2
    ears = [_local(s, f"ear_{i}") for i in range(1, n + 1)]
    assert ears[-1][0] - ears[0][0] == pytest.approx(spec["ear_pitch"])
    types = {i.anchor.name.value: i.type.value for i in s.interfaces}
    assert types == {
        "output": "ServoOutput",
        "flange": "ServoFlange",
        **{f"ear_{i}": "ScrewHole" for i in range(1, n + 1)},
    }
    assert [i.anchor.name.value for i in s.group("ears")] == [
        f"ear_{i}" for i in range(1, n + 1)
    ]


def test_sts3215_is_a_bus_servo():
    with pytest.raises(KeyError, match="BusServo"):
        r.HobbyServo(model="STS3215")
    s = r.BusServo()
    assert s.travel_deg == 360
    assert {i.type.value for i in s.interfaces} == {"ServoOutput", "ServoFlange"}


@pytest.mark.parametrize("style", sorted(r.HORN_STYLES))
def test_horn_styles(style):
    h = r.ServoHorn(style=style)
    face = json.loads(h.interface("face").params.value)
    assert face == {"spline": "21T", "style": style}
    assert _local(h, "spline")[2] == pytest.approx(r.SPLINES["21T"]["shaft_h"])


def test_bad_inputs_fail_loudly():
    with pytest.raises(KeyError, match="known"):
        r.HobbyServo(model="SG91")
    with pytest.raises(ValueError, match="hub"):
        r.ServoHorn(arm_length=3)
    with pytest.raises(ValueError, match="collide"):
        r.ServoLink(model="SG90", length=20, end="servo")
    with pytest.raises(ValueError, match="too short"):
        r.CasterBall(ball="3/4 in", height=12)
    with pytest.raises(KeyError, match="eared"):
        r.ServoBracket(model="STS3215")
    with pytest.raises(ValueError, match="HC-SR04"):
        r.HornBracket(front="hc-sr04", height=30)
    plate = r.ChassisPlate(length=100, width=80)
    with pytest.raises(r.SiteError, match="off the"):
        plate.site("far", 80, 0)


def test_chassis_grid_and_sites():
    p = r.ChassisPlate(length=150, width=110, pitch=10)
    assert len(p.grid) > 100
    assert all(p.contains(x, y) for x, y in p.grid)
    node = p.site("motor", 20, 30, side="bottom")
    assert node.type.value == "PlaneFace"
    assert _local(p, "motor")[2] == pytest.approx(0.0)
    round_plate = r.ChassisPlate(length=120, width=120, shape="round")
    assert all(x * x + y * y <= 60**2 for x, y in round_plate.grid)


def test_bracket_pocket_puts_output_on_the_origin():
    for model in ("SG90", "MG996R"):
        plate = r.ServoMountPlate(model=model)
        assert _local(plate, "servo")[0] == pytest.approx(-r.SERVOS[model]["shaft_dx"])


def test_motor_bracket_hands_mirror():
    a = r.MotorMountBracket(hand="left")
    b = r.MotorMountBracket(hand="right")
    assert a.shaft_x == pytest.approx(-b.shaft_x) == pytest.approx(-21.0)


def test_gearmotor_37d_follows_its_datasheet():
    m = r.Gearmotor37D()
    assert m.part_number == "POLOLU-4755"
    assert m.stall_torque_nm == pytest.approx(3.334, abs=1e-3)  # 340 kg.mm
    assert m.no_load_rpm == pytest.approx(100)
    holes = r.Gearmotor37D.hole_positions()
    assert len(holes) == 6
    # six M3 on a 31 mm circle about the gearbox axis (7 mm off the shaft): 15.5 mm pitch
    for (x0, y0), (x1, y1) in zip(holes, holes[1:] + holes[:1]):
        assert ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5 == pytest.approx(15.5)
    assert {i.type.value for i in m.interfaces} >= {
        "MotorFace",
        "MotorShaft",
        "ScrewHole",
    }
    with pytest.raises(KeyError, match="37D"):
        r.Gearmotor37D(item="0000")
