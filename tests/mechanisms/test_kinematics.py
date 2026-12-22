"""Pure kinematics / sizing math (no CAD)."""

import math

import pytest

from cadbuildr.robotics.mechanisms.kinematics import (
    MOTION_LAWS,
    CamError,
    CamProgram,
    GearTrainError,
    LinkageLockError,
    MechanismError,
    belt_center_distance,
    belt_length,
    cam_pressure_angle,
    cam_profile_points,
    compound_ratio,
    fourbar_input_range,
    fourbar_pose,
    geneva_geometry,
    geneva_wheel_angle,
    grashof,
    lead_travel,
    notch_hinge_stiffness,
    parallel_flexure_stiffness,
    planetary_check,
    rack_travel,
    scissor_lift_height,
    scotch_yoke_x,
    slider_crank_pose,
    slider_crank_stroke,
    timing_pulley_pitch_diameter,
    transmission_angle,
    worm_ratio,
)


@pytest.mark.parametrize(
    "links, kind, is_grashof",
    [
        ((100, 30, 90, 70), "crank-rocker", True),
        ((30, 60, 80, 70), "double-crank", True),
        ((100, 70, 90, 30), "rocker-crank", True),
        ((100, 70, 30, 80), "double-rocker", True),
        ((100, 65, 90, 70), "triple-rocker", False),
        ((100, 50, 100, 50), "change-point", True),
    ],
)
def test_grashof_classification(links, kind, is_grashof):
    r = grashof(*links)
    assert r.kind == kind
    assert r.grashof is is_grashof
    assert r.crank_turns_fully == (kind in ("crank-rocker", "double-crank"))


def test_grashof_rejects_links_that_cannot_close():
    with pytest.raises(LinkageLockError, match="longest link"):
        grashof(300, 30, 90, 70)
    with pytest.raises(MechanismError):
        grashof(100, 0, 90, 70)


@pytest.mark.parametrize("branch", ["open", "crossed"])
@pytest.mark.parametrize("deg", [0, 37, 90, 180, 271])
def test_fourbar_pose_closes(branch, deg):
    g, a, b, c = 100, 30, 90, 70
    pose = fourbar_pose(g, a, b, c, math.radians(deg), branch)
    bx, by = pose.b
    cx, cy = pose.c
    assert math.hypot(bx, by) == pytest.approx(a)
    assert math.hypot(cx - bx, cy - by) == pytest.approx(b)
    assert math.hypot(cx - g, cy) == pytest.approx(c)
    # open: C on the left of B -> D
    cross = (g - bx) * (cy - by) - (0 - by) * (cx - bx)
    assert (cross > 0) == (branch == "open")
    mu = transmission_angle(pose)
    assert 0 <= mu <= math.pi / 2


def test_rocker_input_has_a_range_and_locks_outside_it():
    # double-rocker: the input link cannot turn fully
    lo, hi = fourbar_input_range(100, 70, 30, 80)
    assert 0 < lo < hi < math.pi
    fourbar_pose(100, 70, 30, 80, (lo + hi) / 2)
    with pytest.raises(LinkageLockError, match="cannot assemble"):
        fourbar_pose(100, 70, 30, 80, 0.0)
    assert fourbar_input_range(100, 30, 90, 70) is None  # crank turns fully


def test_slider_crank():
    p0 = slider_crank_pose(30, 90, 0.0)
    p1 = slider_crank_pose(30, 90, math.pi)
    assert p0.x == pytest.approx(120)
    assert p1.x == pytest.approx(60)
    assert slider_crank_stroke(30, 90) == pytest.approx(60)
    mid = slider_crank_pose(30, 90, math.pi / 2)
    assert math.hypot(mid.x - mid.pin[0], mid.pin[1]) == pytest.approx(90)
    with pytest.raises(LinkageLockError):
        slider_crank_pose(30, 20, 0.0)
    assert scotch_yoke_x(10, math.pi / 3) == pytest.approx(5)


@pytest.mark.parametrize("law", sorted(MOTION_LAWS))
def test_motion_laws_are_normalised(law):
    fn = MOTION_LAWS[law]
    assert fn(0.0)[0] == pytest.approx(0.0, abs=1e-12)
    assert fn(1.0)[0] == pytest.approx(1.0)
    # monotonic rise
    values = [fn(i / 50)[0] for i in range(51)]
    assert all(b >= a - 1e-12 for a, b in zip(values, values[1:]))


def test_cam_program_dwell_rise_dwell_return():
    prog = CamProgram.dwell_rise_dwell_return(10, 120, 60, 120, "cycloidal")
    assert prog.lift_at(0) == pytest.approx(0)
    assert prog.lift_at(math.radians(120)) == pytest.approx(10)
    assert prog.lift_at(math.radians(150)) == pytest.approx(10)  # top dwell
    assert prog.lift_at(math.radians(300)) == pytest.approx(0)
    assert prog.lift_at(math.radians(330)) == pytest.approx(0)  # low dwell
    # cycloidal: zero velocity at the ends of the rise
    assert prog.evaluate(1e-6)[1] == pytest.approx(0, abs=1e-6)
    with pytest.raises(CamError, match="exceeds 360"):
        CamProgram.dwell_rise_dwell_return(10, 200, 100, 120)
    with pytest.raises(CamError, match="motion law"):
        CamProgram.dwell_rise_dwell_return(10, law="bogus")


@pytest.mark.parametrize("follower", ["roller", "flat", "knife"])
def test_cam_profile_contacts_the_follower(follower):
    prog = CamProgram.dwell_rise_dwell_return(10, 120, 60, 120, "cycloidal")
    rr = 6.0 if follower == "roller" else 0.0
    pts = cam_profile_points(prog, 30, follower, rr, samples=360)
    assert len(pts) == 360
    if follower == "knife":
        # polar radius = base + lift
        th = math.radians(60)
        x, y = pts[60]
        assert math.hypot(x, y) == pytest.approx(30 + prog.lift_at(th))
    if follower == "roller":
        # every profile point lies rr from the pitch curve
        for i in range(0, 360, 30):
            th = math.radians(i)
            rp = 30 + rr + prog.lift_at(th)
            x, y = pts[i]
            assert math.hypot(x - rp * math.cos(th), y - rp * math.sin(th)) == (
                pytest.approx(rr)
            )


def test_cam_undercut_fails_loudly():
    prog = CamProgram.dwell_rise_dwell_return(40, 30, 0, 30, "harmonic")
    with pytest.raises(CamError, match="undercut"):
        cam_profile_points(prog, 8, "flat")
    with pytest.raises(CamError, match="undercut"):
        cam_profile_points(prog, 8, "roller", 6)
    pa = cam_pressure_angle(
        CamProgram.dwell_rise_dwell_return(10), 25, math.radians(60), 6
    )
    assert 0 < pa < math.radians(45)


def test_geneva_geometry_and_motion():
    g = geneva_geometry(6, 60, 5)
    assert g.crank_radius == pytest.approx(30)
    assert g.wheel_radius == pytest.approx(60 * math.cos(math.pi / 6))
    assert math.degrees(g.drive_angle) == pytest.approx(120)
    beta = math.pi / 2 - math.pi / 6
    assert geneva_wheel_angle(6, 0.0) == pytest.approx(0.0)
    assert geneva_wheel_angle(6, beta) == pytest.approx(-math.pi / 6)
    assert geneva_wheel_angle(6, -beta) == pytest.approx(math.pi / 6)
    # dwell: constant between engagements
    assert geneva_wheel_angle(6, math.radians(100)) == pytest.approx(-math.pi / 6)
    assert geneva_wheel_angle(6, math.radians(250)) == pytest.approx(-math.pi / 6)
    # one driver turn indexes one slot
    assert geneva_wheel_angle(6, 2 * math.pi) == pytest.approx(-math.pi / 3)
    # continuous across the engagement edges
    for edge in (beta, 2 * math.pi - beta):
        assert geneva_wheel_angle(6, edge - 1e-7) == pytest.approx(
            geneva_wheel_angle(6, edge + 1e-7), abs=1e-5
        )
    with pytest.raises(MechanismError):
        geneva_geometry(2, 60)


def test_planetary_check():
    ok = planetary_check(15, 12, 3)
    assert ok.ok and ok.ring == 39 and ok.ratio == pytest.approx(3.6)
    bad = planetary_check(15, 12, 4)
    assert not bad.ok and "not an integer" in bad.problems[0]
    crowded = planetary_check(12, 30, 6)
    assert any("collide" in p for p in crowded.problems)
    assert any("undercut" in p for p in planetary_check(8, 12, 2).problems)
    assert any("concentric" in p for p in planetary_check(15, 12, 3, ring=40).problems)


def test_ratios_belts_screws_flexures():
    assert compound_ratio([(12, 36), (10, 40)]) == pytest.approx(12)
    with pytest.raises(GearTrainError):
        compound_ratio([(0, 10)])
    assert worm_ratio(40, 2) == 20
    L = belt_length(100, 20, 40)
    assert belt_center_distance(L, 20, 40) == pytest.approx(100)
    with pytest.raises(MechanismError, match="too short"):
        belt_center_distance(50, 20, 40)
    assert timing_pulley_pitch_diameter(20) == pytest.approx(40 / math.pi)
    assert lead_travel(2 * math.pi, 8) == pytest.approx(8)
    assert rack_travel(math.pi, 15) == pytest.approx(15 * math.pi)
    assert notch_hinge_stiffness(70000, 6, 0.5, 3) > 0
    k1 = parallel_flexure_stiffness(70000, 8, 0.8, 40)
    assert parallel_flexure_stiffness(70000, 8, 1.6, 40) == pytest.approx(8 * k1)
    assert scissor_lift_height(100, math.pi / 6, 3) == pytest.approx(150)
