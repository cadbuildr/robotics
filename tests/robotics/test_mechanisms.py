"""Assemblies: built by connect only (check() clean), poses move the joints,
travel limits hold, and geometry lands where the frames say."""

import math

import numpy as np
import pytest

import cadbuildr.robotics as r
from cadbuildr.foundation import Assembly
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.interfaces import IncompatibleInterfaces
from cadbuildr.foundation.compute_functions import tf_in_component


def _pos(asm, anchor):
    t, _ = tf_in_component(anchor.frame, asm)
    return np.array(t)


def _clean(asm):
    issues = [i for i in asm.check() if i["severity"] != "info"]
    assert issues == []
    assert show_dag(asm)["checks"] == []
    # one connection per placed component (everything but the grounded one)
    assert len(asm.joints) == len(asm.components) - 1


def test_servo_horn_link_chain():
    asm = Assembly()
    plate = r.ServoMountPlate(model="SG90")
    asm.ground(plate)
    servo = r.HobbyServo(model="SG90")
    r.mount_servo(asm, servo, plate.interface("servo"))
    horn = r.ServoHorn(style="double", spline="21T")
    joint = r.drive(asm, servo, horn, angle_deg=0)
    link = r.ServoLink(model="SG90", length=50, end="tip")
    r.attach(asm, link, horn)
    _clean(asm)
    # the output axis is on the plate origin, the horn face on top of it
    out = _pos(asm, servo.anchor("output"))
    assert out[:2] == pytest.approx([0.0, 0.0], abs=1e-6)
    tip0 = _pos(asm, link.anchor("tip"))
    assert tip0[1] == pytest.approx(0.0, abs=1e-6)
    joint.set(90)
    tip90 = _pos(asm, link.anchor("tip"))
    assert tip90[0] == pytest.approx(0.0, abs=1e-6)
    assert abs(tip90[1]) == pytest.approx(abs(tip0[0]), abs=1e-6)
    assert joint.angle_deg == pytest.approx(90)
    lim = joint.joint.limits
    assert (lim.min.value, lim.max.value) == pytest.approx((-math.pi / 2, math.pi / 2))


def test_travel_is_enforced():
    asm = Assembly()
    plate = r.ServoMountPlate(model="SG90")
    asm.ground(plate)
    servo = r.HobbyServo(model="SG90")
    r.mount_servo(asm, servo, plate.interface("servo"))
    with pytest.raises(r.ServoTravelError, match="outside its travel"):
        r.drive(asm, servo, r.ServoHorn(), angle_deg=120)
    j = r.drive(asm, servo, r.ServoHorn(), angle_deg=0, limits_deg=(-45, 45))
    with pytest.raises(r.ServoTravelError):
        j.set(60)
    with pytest.raises(ValueError, match="exceed"):
        r.drive(asm, servo, r.ServoHorn(), limits_deg=(-100, 100))


def test_wrong_spline_or_frame_does_not_mate():
    asm = Assembly()
    plate = r.ServoMountPlate(model="MG996R")
    asm.ground(plate)
    with pytest.raises(IncompatibleInterfaces, match="frame"):
        r.mount_servo(asm, r.HobbyServo(model="SG90"), plate.interface("servo"))
    servo = r.HobbyServo(model="MG996R")
    r.mount_servo(asm, servo, plate.interface("servo"))
    with pytest.raises(IncompatibleInterfaces, match="spline"):
        r.drive(asm, servo, r.ServoHorn(spline="21T"))


def test_ear_screws_are_stdlib_screws():
    asm = Assembly()
    plate = r.ServoMountPlate(model="SG90")
    asm.ground(plate)
    servo = r.HobbyServo(model="SG90")
    r.mount_servo(asm, servo, plate.interface("servo"))
    screws = r.screw_ears(asm, servo)
    assert [type(s).__name__ for s in screws] == ["DIN912Screw", "DIN912Screw"]
    _clean(asm)


@pytest.mark.parametrize("model", ["SG90", "MG996R"])
def test_pan_tilt_poses(model):
    pt = r.PanTilt(model=model, screws=True)
    _clean(pt)
    sensor = pt.sensor.anchor("face")
    p0 = _pos(pt, sensor)
    pt.set_pose("look_left")
    assert pt.pose == {"pan": 60, "tilt": 0}
    p1 = _pos(pt, sensor)
    # pan turns about the vertical axis through the origin: radius and height kept
    assert np.hypot(*p1[:2]) == pytest.approx(np.hypot(*p0[:2]), abs=1e-6)
    assert p1[2] == pytest.approx(p0[2], abs=1e-6)
    pt.set_pose({"tilt": 35})
    assert _pos(pt, sensor)[2] != pytest.approx(p0[2], abs=1.0)
    with pytest.raises(KeyError, match="unknown pose"):
        pt.set_pose("dance")
    with pytest.raises(r.ServoTravelError):
        pt.set_pose({"pan": 120})


def test_pan_tilt_inputs_match_set_pose():
    a = r.PanTilt(pan=40, tilt=-20)
    b = r.PanTilt().set_pose({"pan": 40, "tilt": -20})
    for x, y in zip(a.components, b.components):
        assert x.frame.position == pytest.approx(y.frame.position, abs=1e-6)


def test_leg2dof_poses_and_reach():
    leg = r.Leg2DoF(femur_length=45, tibia_length=55)
    _clean(leg)
    assert leg.interface("mount").type.value == "ServoFlange"
    hip_axis = _pos(leg, leg.chain.hip_servo.anchor("output"))
    knee_axis = _pos(leg, leg.chain.knee_servo.anchor("output"))
    assert np.hypot(*(knee_axis - hip_axis)[:2]) == pytest.approx(45.0, abs=1e-6)
    for name in leg.POSES:
        leg.set_pose(name)
        assert leg.pose == {k: float(v) for k, v in leg.POSES[name].items()}
        assert np.hypot(
            *(_pos(leg, leg.chain.knee_servo.anchor("output")) - hip_axis)[:2]
        ) == pytest.approx(45.0, abs=1e-6)


def test_leg3dof_coxa_yaws_the_whole_leg():
    leg = r.Leg3DoF()
    _clean(leg)
    toe = leg.chain.foot.anchor("tip")
    axis = _pos(leg, leg.coxa_servo.anchor("output"))
    p0 = _pos(leg, toe) - axis
    leg.set_pose({"coxa": 30})
    p1 = _pos(leg, toe) - axis
    a0, a1 = math.atan2(p0[1], p0[0]), math.atan2(p1[1], p1[0])
    assert math.degrees(a1 - a0) == pytest.approx(30.0, abs=1e-6)
    assert p1[2] == pytest.approx(p0[2], abs=1e-6)


def test_leg_mounts_on_a_body():
    body = Assembly()
    plate = r.ChassisPlate(length=120, width=120, shape="round")
    body.ground(plate)
    servo = r.HobbyServo()
    seat = r.ServoMountPlate(model="SG90")
    body.connect(seat.interface("base"), plate.site("hip", 30, 0))
    r.mount_servo(body, servo, seat.interface("servo"))
    leg = r.Leg2DoF()
    assert leg.interface("mount")  # exposed for a body to connect


def test_sesame_style_leg_chain():
    """The Sesame quadruped's chain: SG90 -> horn -> blade femur -> knee SG90
    on the femur's strap-on seat -> curved foot pressed on the spline."""
    asm = Assembly()
    hip = r.HobbyServo(model="SG90")
    asm.ground(hip)
    femur = r.FemurLink()
    foot = r.CurvedFootLink(hub="spline")
    chain = r.servo_leg(
        asm,
        hip,
        femur,
        foot,
        model="SG90",
        hip=-58,
        knee=61,
        femur_seat="knee_servo",
        foot_mount="knee",
    )
    _clean(asm)
    assert len(chain.horns) == 1  # the foot rides the spline directly
    knee_out = _pos(asm, chain.knee_servo.anchor("output"))
    knee_bore = _pos(asm, femur.anchor("knee"))
    # the strap-on seat puts the knee servo output on the femur's knee bore axis
    assert np.linalg.norm((knee_out - knee_bore)[:2]) == pytest.approx(0.0, abs=1e-6)
    chain.knee.set(0)
    chain.hip.set(0)
    assert chain.hip.angle_deg == 0


@pytest.mark.parametrize(
    "kw",
    [
        {},
        {"sensor": False},
        {
            "wheel": "N20 43x19",
            "length": 110,
            "width": 80,
            "caster": "1/2 in",
            "sensor": False,
            "underslung": True,
        },
    ],
)
def test_robot_car_rides_level(kw):
    car = r.RobotCar(**kw)
    _clean(car)
    floor = _pos(car, car.caster.anchor("floor"))[2]
    for side, w in car.wheels.items():
        centre = _pos(car, w.anchor("bore"))
        assert centre[2] - w.diameter / 2.0 == pytest.approx(floor, abs=1e-6), side
    l, rgt = _pos(car, car.wheels["left"].anchor("bore")), _pos(
        car, car.wheels["right"].anchor("bore")
    )
    assert l[0] == pytest.approx(rgt[0]) and l[1] == pytest.approx(-rgt[1])
    car.set_wheel_angle(90)  # spinning a wheel keeps it on its axle
    assert _pos(car, car.wheels["left"].anchor("bore")) == pytest.approx(l, abs=1e-6)


def test_robot_car_rejects_a_caster_that_cannot_fit():
    with pytest.raises(ValueError, match="underslung"):
        r.RobotCar(wheel="N20 43x19", length=110, width=80, sensor=False)


def test_robot_car_with_esp32():
    pytest.importorskip("cadbuildr.electronics")
    car = r.RobotCar(board="ESP32 DevKit")
    assert [i for i in car.check() if i["severity"] != "info"] == []
    bottom = _pos(car, car.board.board.anchor("bottom"))
    assert bottom[2] == pytest.approx(car.plate.thickness)


def test_claw_gripper_opens_and_closes():
    g = r.ClawGripper(opening=0)
    _clean(g)
    tip = g.jaw.anchor("tip")
    closed = _pos(g, tip)
    g.set_pose("open")
    opened = _pos(g, tip)
    assert opened[1] > closed[1] + 20  # the jaw swings toward +Y
    assert opened[2] == pytest.approx(closed[2])
    with pytest.raises(r.ServoTravelError):
        g.set_pose({"opening": -10})  # cannot close past the pads
    with pytest.raises(ValueError, match="too short"):
        r.ClawPalm(length=30)
