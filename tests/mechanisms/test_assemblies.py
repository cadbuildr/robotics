"""Every configurable builds a DAG; assemblies close their loops, move by
their pose inputs and relations, and fail loudly."""

import json
import math

import pytest

from cadbuildr.foundation.compute_functions import component_frames
from cadbuildr.foundation.library import get_manifest
from cadbuildr.foundation.math_utils import (
    quaternion_rotate_vector,
    tf_relative_to_frame,
)
from cadbuildr.robotics.mechanisms import (
    CamFollower,
    FourBar,
    GearTrainError,
    GenevaDrive,
    LeadScrewStage,
    LinkageLockError,
    MechanismError,
    PlanetaryGearbox,
    RackPinionStage,
    SimpleGearTrain,
    SliderCrank,
    geneva_wheel_angle,
)
from cadbuildr.robotics.mechanisms.kinematics import CamError

MANIFEST = get_manifest("cadbuildr.robotics.mechanisms")
ITEMS = {i["cls"]: i for i in MANIFEST["items"]}


def _world(anchor, assembly):
    t, q = tf_relative_to_frame(anchor.frame, component_frames(assembly))
    x = quaternion_rotate_vector(q, [1.0, 0.0, 0.0])
    return t, math.atan2(x[1], x[0])


def _errors(assembly):
    return [i for i in assembly.check() if i["severity"] in ("error", "warning")]


def test_manifest_is_clean_and_toolbar_lists_everything():
    assert "errors" not in MANIFEST
    assert MANIFEST["library"]["id"] == "robotics.mechanisms"
    assert MANIFEST["toolbar"]["tab"] == "Mechanisms"
    listed = {i for s in MANIFEST["toolbar"]["sections"] for i in s["items"]}
    assert listed == {i["id"] for i in MANIFEST["items"]}
    assert len(MANIFEST["items"]) >= 20
    json.dumps(MANIFEST)


def _item_cases():
    from cadbuildr.foundation.library import find_item

    cases = []
    for cls, item in ITEMS.items():
        cases.append((cls, {}))
        for preset in item.get("configurations") or []:
            values = preset["values"]
            if set(values) <= {"bearing", "material"}:
                continue  # auto presets of a table input
            cases.append((cls, values))
    return cases, find_item


CASES, _FIND = _item_cases()


@pytest.mark.parametrize(
    "cls, values", CASES, ids=[f"{c}-{i}" for i, (c, _) in enumerate(CASES)]
)
def test_every_item_and_configuration_builds_a_dag(cls, values):
    item = _FIND(ITEMS[cls]["id"])
    obj = item.obj(**values)
    dag = obj.to_dag()
    assert dag
    if hasattr(obj, "check"):
        assert _errors(obj) == [], (cls, values)


@pytest.mark.parametrize("deg", [0, 45, 135, 225, 330])
def test_fourbar_moves_and_loop_stays_closed(deg):
    fb = FourBar()
    fb.set_pose(deg)
    assert _errors(fb) == []
    tip, _ = _world(fb.links["crank"].anchor("b_top"), fb)
    assert tip[0] == pytest.approx(30 * math.cos(math.radians(deg)), abs=1e-6)
    assert tip[1] == pytest.approx(30 * math.sin(math.radians(deg)), abs=1e-6)
    c1, _ = _world(fb.links["coupler"].anchor("b_bottom"), fb)
    c2, _ = _world(fb.links["rocker"].anchor("b_top"), fb)
    assert c1 == pytest.approx(c2, abs=1e-6)


def test_fourbar_grashof_and_lock():
    fb = FourBar(ground=100, crank=70, coupler=30, rocker=80, crank_angle=70)
    assert fb.grashof.kind == "double-rocker"
    with pytest.raises(LinkageLockError):
        FourBar(ground=100, crank=70, coupler=30, rocker=80, crank_angle=0)
    with pytest.raises(LinkageLockError):
        fb.set_pose(0)
    assert 0 < FourBar().transmission_angle_deg <= 90


def test_chebyshev_coupler_point_runs_nearly_straight():
    fb = FourBar(
        ground=100,
        crank=125,
        coupler=50,
        rocker=125,
        coupler_point=25,
        branch="crossed",
        crank_angle=70,
    )
    ys = []
    for deg in range(45, 96, 10):
        fb.set_pose(deg)
        p, _ = _world(fb.links["coupler"].anchor("p_top"), fb)
        ys.append(p[1])
    assert max(ys) - min(ys) < 0.5  # mm over a ~70 mm stroke


@pytest.mark.parametrize("deg", [0, 90, 180, 270])
def test_slider_crank_slider_position(deg):
    sc = SliderCrank(crank=30, rod=90, crank_angle=deg)
    assert _errors(sc) == []
    x, _ = _world(sc.links["slider"].anchor("pivot_top"), sc)
    t = math.radians(deg)
    expected = 30 * math.cos(t) + math.sqrt(90**2 - (30 * math.sin(t)) ** 2)
    assert x[0] == pytest.approx(expected, abs=1e-6)


def test_cam_follower_follows_the_motion_law():
    cf = CamFollower(cam_angle=0)
    lifts = []
    for deg in range(0, 360, 30):
        cf.set_pose(deg)
        assert _errors(cf) == []
        contact, _ = _world(cf.rod.anchor("contact"), cf)
        lifts.append(contact[1] - (25 + 6))  # minus base + roller radius
        assert lifts[-1] == pytest.approx(cf.follower_lift, abs=1e-6)
    assert min(lifts) == pytest.approx(0, abs=1e-6)
    assert max(lifts) == pytest.approx(10, abs=1e-6)
    with pytest.raises(CamError):
        CamFollower(base_radius=6, lift=40, rise_deg=30, return_deg=30, follower="flat")


def test_geneva_drive_indexes_and_dwells():
    gd = GenevaDrive(slots=6)
    for deg in (0, 30, 59, 61, 120, 180, 300, 360):
        gd.set_pose(deg)
        assert gd.wheel_angle_deg == pytest.approx(
            math.degrees(geneva_wheel_angle(6, math.radians(deg))), abs=1e-9
        )
        _, yaw = _world(gd.wheel.anchor("axis"), gd)
        assert math.degrees(yaw) == pytest.approx(
            math.degrees(
                math.atan2(
                    math.sin(math.radians(gd.wheel_angle_deg)),
                    math.cos(math.radians(gd.wheel_angle_deg)),
                )
            ),
            abs=1e-6,
        )
    gd.set_pose(30)
    # pin at its slot: the pin is on the slot's centre line
    pin, _ = _world(gd.driver.anchor("pin"), gd)
    centre, yaw = _world(gd.wheel.anchor("axis"), gd)
    slot_dir = yaw + math.pi
    rel = (pin[0] - centre[0], pin[1] - centre[1])
    assert -rel[0] * math.sin(slot_dir) + rel[1] * math.cos(slot_dir) == pytest.approx(
        0, abs=1e-6
    )


def test_planetary_ratio_through_relations():
    pg = PlanetaryGearbox()
    assert pg.ratio == pytest.approx(3.6)
    assert pg.teeth == {"sun": 15, "planet": 12, "ring": 39}
    pg.set_input_angle(360)
    assert pg.carrier_angle_deg == pytest.approx(100)
    assert _errors(pg) == []
    # planet centres orbit with the carrier
    centre, _ = _world(pg.planet_gears[0].anchor("axis"), pg)
    orbit = 1.5 * (15 + 12) / 2
    assert math.degrees(math.atan2(centre[1], centre[0])) == pytest.approx(
        100, abs=1e-6
    )
    assert math.hypot(centre[0], centre[1]) == pytest.approx(orbit)
    # every part is connected (no coordinates)
    assert not [i for i in pg.check() if i["code"] == "coordinates"]


def test_planetary_bad_tooth_counts_fail_loudly():
    with pytest.raises(GearTrainError, match="not an integer"):
        PlanetaryGearbox(sun=15, planet=12, planets=4)
    with pytest.raises(GearTrainError, match="too small"):
        PlanetaryGearbox(sun=12, planet=12, planets=3, module=0.5)


def test_simple_gear_train_ratio_and_idler():
    st = SimpleGearTrain(z_input=12, z_output=36)
    st.set_input_angle(90)
    assert math.degrees(st.output_joint.angle.value) == pytest.approx(
        -30 + math.degrees(math.pi / 36)
    )
    idle = SimpleGearTrain(z_input=15, z_idler=20, z_output=30)
    idle.set_input_angle(60)
    # output turns the same way as the input with an idler, at 15/30
    out = idle.output_joint.angle.value
    # idler: -(15/20) 60 + 9 (its mesh phase) = -36; output: -(20/30)(-36) + 6 = 30
    assert math.degrees(out) == pytest.approx(30, abs=1e-6)


def test_rack_travel_is_angle_times_pitch_radius():
    rs = RackPinionStage(module=1.5, pinion_teeth=20)
    rs.set_pose(90)
    assert rs.travel == pytest.approx(15 * math.pi / 2)
    rs.set_pose(-45)
    assert rs.travel == pytest.approx(-15 * math.pi / 4)
    assert _errors(rs) == []


def test_lead_screw_travel_and_loops():
    st = LeadScrewStage(lead=8, with_thread=False)
    st.set_pose(-720)
    assert st.travel == pytest.approx(16)
    assert _errors(st) == []
    lh = LeadScrewStage(lead=2, left_hand=True, with_thread=False)
    lh.set_pose(360)
    assert lh.travel == pytest.approx(2)
    with pytest.raises(MechanismError, match="carriage start"):
        LeadScrewStage(start=500)


@pytest.mark.parametrize("deg", [0, 60, 150, 270])
def test_scotch_yoke_is_harmonic_and_pin_stays_in_slot(deg):
    from cadbuildr.foundation.placement import loop_closure_error
    from cadbuildr.robotics.mechanisms import ScotchYoke

    sy = ScotchYoke(crank=30, crank_angle=0)
    sy.set_pose(deg)
    assert sy.yoke_x == pytest.approx(30 * math.cos(math.radians(deg)))
    pos, ang = loop_closure_error(sy.slot_joint, sy)
    assert pos == pytest.approx(0, abs=1e-6) and ang == pytest.approx(0, abs=1e-6)
