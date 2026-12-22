"""Sesame-driven helpers: horn zero offsets, seats on both link faces, the
round4 horn, multi-leg poses, gaits, the turning hip and floor grounding."""

import math

import numpy as np
import pytest

import cadbuildr.robotics as r
from cadbuildr.foundation import Assembly
from cadbuildr.foundation.compute_functions import tf_in_component
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.interfaces import IncompatibleInterfaces


def _pos(asm, anchor):
    return np.array(tf_in_component(anchor.frame, asm)[0])


def _clean(asm):
    assert [i for i in asm.check() if i["severity"] != "info"] == []
    assert show_dag(asm)["checks"] == []


def _servo_on_plate():
    asm = Assembly()
    plate = r.ServoMountPlate(model="SG90")
    asm.ground(plate)
    servo = r.HobbyServo(model="SG90")
    r.mount_servo(asm, servo, plate.interface("servo"))
    return asm, servo


def test_zero_offset_shifts_pose_and_limits():
    asm, servo = _servo_on_plate()
    horn = r.ServoHorn()
    j = r.drive(asm, servo, horn, 0, zero_deg=-32)
    assert j.angle_deg == pytest.approx(0)
    assert j.servo_deg == pytest.approx(-32)
    assert math.degrees(j.joint.angle.value) == pytest.approx(-32)
    assert (j.lo_deg, j.hi_deg) == pytest.approx((-58, 122))
    j.set(100)  # servo at +68: inside the travel
    assert j.servo_deg == pytest.approx(68)
    with pytest.raises(r.ServoTravelError):
        j.set(-60)  # servo at -92
    with pytest.raises(ValueError, match="zero_deg"):
        r.drive(asm, servo, r.ServoHorn(), zero_deg=120)


def test_zero_offset_matches_a_plain_angle():
    a, s1 = _servo_on_plate()
    h1 = r.ServoHorn()
    r.drive(a, s1, h1, 10, zero_deg=20)
    b, s2 = _servo_on_plate()
    h2 = r.ServoHorn()
    r.drive(b, s2, h2, 30)
    assert _pos(a, h1.anchor("arm_1_1")) == pytest.approx(_pos(b, h2.anchor("arm_1_1")))


def test_links_have_seats_on_both_faces():
    link = r.ServoLink(end="servo")
    names = {i.anchor.name.value: i.type.value for i in link.interfaces}
    assert names == {
        "horn": "HornMount",
        "horn_top": "HornMount",
        "servo": "ServoPocket",
        "servo_under": "ServoPocket",
    }
    femur = {i.anchor.name.value for i in r.FemurLink().interfaces}
    assert femur == {"horn", "horn_top", "knee_servo", "knee_servo_under"}
    foot = {i.anchor.name.value for i in r.CurvedFootLink(hub="spline").interfaces}
    assert foot == {"knee", "knee_top"}


def test_servo_under_puts_the_next_output_below_the_link():
    asm, servo = _servo_on_plate()
    horn = r.ServoHorn()
    r.drive(asm, servo, horn)
    link = r.ServoLink(length=50, end="servo")
    r.attach(asm, link, horn)
    knee = r.HobbyServo()
    r.mount_servo(asm, knee, link.interface("servo_under"))
    _clean(asm)
    out = _pos(asm, knee.anchor("output"))
    hip = _pos(asm, servo.anchor("output"))
    assert np.hypot(*(out - hip)[:2]) == pytest.approx(50.0)
    assert (
        out[2] < _pos(asm, link.anchor("horn"))[2]
    )  # output points down, under the link


def test_round4_horn_matches_the_femur():
    h = r.ServoHorn(style="round4")
    assert h.arm_length == pytest.approx(5.6)
    holes = [a for a in h.anchors if a.name.value.startswith("arm_")]
    assert len(holes) == 4
    asm, servo = _servo_on_plate()
    r.drive(asm, servo, h)
    r.attach(asm, r.FemurLink(), h)  # round4 <-> round4
    asm2, servo2 = _servo_on_plate()
    double = r.ServoHorn(style="double")
    r.drive(asm2, servo2, double)
    with pytest.raises(IncompatibleInterfaces, match="style"):
        r.attach(asm2, r.FemurLink(), double)


def test_servo_leg_picks_the_femur_horn():
    asm = Assembly()
    hip = r.HobbyServo()
    asm.ground(hip)
    chain = r.servo_leg(
        asm,
        hip,
        r.FemurLink(),
        r.CurvedFootLink(hub="spline"),
        femur_seat="knee_servo",
        foot_mount="knee",
    )
    assert chain.horns[0].style == "round4"
    _clean(asm)


def test_apply_leg_poses_checks_before_moving():
    # build two independent legs on one plate
    asm = Assembly()
    deck = r.ChassisPlate(length=200, width=100)
    asm.ground(deck)
    legs = {}
    for name, x in (("a", -50), ("b", 50)):
        seat = r.ServoMountPlate()
        asm.connect(seat.interface("base"), deck.site(name, x, 0))
        s = r.HobbyServo()
        r.mount_servo(asm, s, seat.interface("servo"))
        legs[name] = r.servo_leg(
            asm, s, r.ServoLink(end="servo"), r.ServoLink(end="tip"), prefix=name
        )
    r.apply_leg_poses(legs, {"a": (30, 40)})
    assert legs["a"].hip.angle_deg == pytest.approx(30)
    assert legs["b"].knee.angle_deg == pytest.approx(0)
    before = {k: (c.hip.angle_deg, c.knee.angle_deg) for k, c in legs.items()}
    with pytest.raises(r.ServoTravelError):
        r.apply_leg_poses(legs, {"a": (10, 10), "b": (0, 120)})
    assert {k: (c.hip.angle_deg, c.knee.angle_deg) for k, c in legs.items()} == before
    with pytest.raises(ValueError, match="angles"):
        r.apply_leg_poses(legs, {"a": (1, 2, 3)})
    with pytest.raises(KeyError, match="unknown legs"):
        r.apply_leg_poses(legs, {"z": (0, 0)})


def test_gaits_have_full_tables():
    for gait, n_legs, n_frames in (
        (r.trot(), 4, 6),
        (r.creep(), 4, 12),
        (r.tripod(), 6, 6),
        (r.wave(), 6, 18),
    ):
        assert len(gait) == n_frames
        for f in gait.keyframes:
            assert len(f) == n_legs
        lift = gait.keyframes[0][next(iter(gait.keyframes[0]))]  # frame 0 lifts group 1
        lifted = {leg for f in gait.keyframes for leg, p in f.items() if p == lift}
        assert len(lifted) == n_legs  # every leg swings once per cycle
    t = r.trot()
    assert (
        t.frame(0)["front_left"]
        == t.frame(0)["rear_right"]
        != t.frame(0)["front_right"]
    )


def test_servo_leg3_turning_hip():
    asm = Assembly()
    coxa = r.HobbyServo()
    asm.ground(coxa)
    chain = r.servo_leg3(
        asm, coxa, r.ServoLink(end="servo"), r.ServoLink(end="tip"), coxa=0
    )
    _clean(asm)
    axis = _pos(asm, coxa.anchor("output"))
    p0 = _pos(asm, chain.toe) - axis
    chain.coxa.set(45)
    p1 = _pos(asm, chain.toe) - axis
    assert math.degrees(
        math.atan2(p1[1], p1[0]) - math.atan2(p0[1], p0[0])
    ) == pytest.approx(45)
    assert len(r.leg_joints(chain)) == 3


def test_ground_on_toes_puts_the_lowest_toes_on_the_floor():
    q = r.Quadruped(pose="stand")
    q.rest_on_floor()
    zs = [_pos(q, c.toe)[2] for c in q.legs.values()]
    assert min(zs) == pytest.approx(-r.Quadruped.TOE_RADIUS, abs=1e-6) or min(
        zs
    ) == pytest.approx(0.0, abs=1e-6)
    assert all(z >= min(zs) - 1e-6 for z in zs)
