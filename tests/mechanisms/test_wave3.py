"""Belt drive, compound / worm trains, toggle clamp, scissor lift, coupler
curves, Watt linkage, ratchet & pawl, planetary cover — plus numeric tooth
mesh checks (no overlap, bounded backlash) on the real outlines."""

import math

import pytest

from cadbuildr.foundation.compute_functions import component_frames
from cadbuildr.foundation.math_utils import (
    quaternion_rotate_vector,
    tf_relative_to_frame,
)
from cadbuildr.robotics.mechanisms import (
    BeltDrive,
    CompoundGearTrain,
    FourBar,
    GearTrainError,
    MechanismError,
    PlanetaryGearbox,
    RatchetPawl,
    ScissorLift,
    ToggleClamp,
    WormDrive,
    internal_gear_cutter_outline,
)
from cadbuildr.robotics.mechanisms.belts import (
    GT2_PLD,
    gt2_belt_layout,
    gt2_belt_outlines,
    gt2_tooth_section,
)
from cadbuildr.robotics.mechanisms.gear_trains import worm_axial_points
from cadbuildr.robotics.mechanisms.kinematics import (
    belt_length,
    compound_layout_check,
    fourbar_coupler_curve,
    ratchet_outline_radius,
    watt_linkage,
    worm_geometry,
)
from cadbuildr.stdlib.power_transmission.gears.spur_gear_part import spur_gear_outline


def _world(anchor, assembly):
    t, q = tf_relative_to_frame(anchor.frame, component_frames(assembly))
    x = quaternion_rotate_vector(q, [1.0, 0.0, 0.0])
    return t, math.atan2(x[1], x[0])


def _errors(assembly):
    return [i for i in assembly.check() if i["severity"] in ("error", "warning")]


def _place(pts, x, y, a):
    c, s = math.cos(a), math.sin(a)
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in pts]


def _inside(pt, poly):
    x, y = pt
    hit = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


def _dist_to_poly(pt, poly):
    best = math.inf
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        dx, dy = x2 - x1, y2 - y1
        t = max(
            0.0, min(1.0, ((pt[0] - x1) * dx + (pt[1] - y1) * dy) / (dx * dx + dy * dy))
        )
        best = min(best, math.hypot(pt[0] - x1 - t * dx, pt[1] - y1 - t * dy))
    return best


@pytest.mark.parametrize("angle", [0, 13, 40, 90])
def test_planetary_teeth_do_not_overlap_and_backlash_is_bounded(angle):
    pg = PlanetaryGearbox(input_angle=angle)
    m, t = pg.module, pg.teeth
    zp, zr = t["planet"], t["ring"]
    sx, sy, sa = (*_world(pg.sun_gear.anchor("axis"), pg)[0][:2], 0.0)
    _, sa = _world(pg.sun_gear.anchor("axis"), pg)
    sun = _place(spur_gear_outline(m, t["sun"]), sx, sy, sa)
    _, ra = _world(pg.ring_gear.anchor("axis"), pg)
    base = 0.0 if zp % 2 else math.pi / zp
    # ring tooth spaces = the cutter outline turned by the ring phase
    cutter = _place(internal_gear_cutter_outline(m, zr), 0, 0, ra + base * zp / zr)
    for gear in pg.planet_gears:
        (px, py, _), pa = _world(gear.anchor("axis"), pg)
        # centre distances: sun-planet and planet-ring
        assert math.hypot(px - sx, py - sy) == pytest.approx(m * (t["sun"] + zp) / 2)
        assert math.hypot(px, py) == pytest.approx(m * (zr - zp) / 2)
        planet = _place(spur_gear_outline(m, zp, flank_points=12), px, py, pa)
        # no planet point inside the sun, none in the ring's material
        assert not any(_inside(p, sun) for p in planet)
        assert all(_inside(p, cutter) for p in planet)
        # backlash: the closest approach stays small (teeth really engage)
        gap_sun = min(_dist_to_poly(p, sun) for p in planet)
        gap_ring = min(_dist_to_poly(p, cutter) for p in planet)
        assert gap_sun < 0.25 * m and gap_ring < 0.25 * m


def test_planetary_cover_bolts_pattern_and_checks():
    pg = PlanetaryGearbox(cover=True, bolts=6)
    assert len(pg.screws) == 6
    assert _errors(pg) == []
    pg.set_input_angle(180)
    assert pg.carrier_angle_deg == pytest.approx(50)
    # screws sit on the bolt circle, 60 deg apart
    angles = []
    for screw in pg.screws:
        (x, y, _), _ = _world(screw.anchor("tip"), pg)
        angles.append(round(math.degrees(math.atan2(y, x))) % 360)
    angles.sort()
    assert angles == [0, 60, 120, 180, 240, 300]


def test_compound_train_ratio_and_layout_errors():
    ct = CompoundGearTrain(z1=12, z2=36, z3=12, z4=36)
    assert ct.ratio == pytest.approx(9)
    ct.set_pose(0)
    o0 = ct.output_joint.angle.value
    ct.set_pose(360)
    assert math.degrees(ct.output_joint.angle.value - o0) == pytest.approx(40)
    assert _errors(ct) == []
    assert compound_layout_check(1.5, [(12, 60), (12, 14)], 8)  # big gear hits shaft 3
    with pytest.raises(GearTrainError, match="does not fit"):
        CompoundGearTrain(z1=12, z2=60, z3=12, z4=14)


def test_two_stage_gearbox_example_meshes_in_two_layers():
    # examples/two_stage_gearbox.py: 15/45 then 20/40 at module 1.5
    m, fw = 1.5, 6.0
    ct = CompoundGearTrain(z1=15, z2=45, z3=20, z4=40, input_angle=30)
    assert ct.ratio == pytest.approx(6)
    at = {
        c.name.value: tf_relative_to_frame(c.frame, ct.frame)[0]
        for c in ct.components
        if c.name.value.startswith("gear_")
    }
    pairs = [("gear_0_15", "gear_1_45", 15, 45), ("gear_1_20", "gear_2_40", 20, 40)]
    for a, b, za, zb in pairs:
        # a meshing pair shares its layer (same z) at the pitch centre distance
        assert at[a][2] == pytest.approx(at[b][2])
        assert math.dist(at[a][:2], at[b][:2]) == pytest.approx(m * (za + zb) / 2)
    # the compound shaft carries both stages, one layer above the other, and
    # the stage-1 gear (z 45) clears the stage-2 output gear's face by > 0
    assert at["gear_1_45"][:2] == pytest.approx(at["gear_1_20"][:2])
    assert at["gear_1_20"][2] - at["gear_1_45"][2] > fw
    # the big stage-1 gear's tip circle stays clear of the output shaft
    tip_45 = m * (45 + 2) / 2
    assert math.dist(at["gear_1_45"][:2], at["gear_2_40"][:2]) > tip_45 + 4.0
    assert _errors(ct) == []


def test_worm_drive_ratio_lead_and_profile():
    wd = WormDrive(wheel_teeth=30, starts=1, with_thread=False)
    wd.set_pose(3600)
    assert wd.wheel_angle_deg == pytest.approx(120)
    assert wd.self_locking is True
    assert 0.3 < wd.efficiency < 0.7
    wheel = wd.wheel
    assert wheel.throat_diameter == pytest.approx(2 * (32.5 - (10 - 1.5)))
    assert wheel.helix_twist_deg == pytest.approx(
        math.degrees(wheel.face_width * math.tan(wd.geometry.lead_angle) / 22.5)
    )
    two = worm_geometry(1.5, 2, 30, 20)
    assert two.ratio == 15 and not two.self_locking(0.08)
    assert _errors(wd) == []
    # ZA axial section: tooth thickness pi m / 2 on the pitch line (x = 1.25 m)
    m = 1.5
    (x0, z0), (x1, z1), _, _ = worm_axial_points(m, overlap=0.0)
    half = z0 + (z1 - z0) * (1.25 * m - x0) / (x1 - x0)
    assert -2 * half == pytest.approx(math.pi * m / 2)
    assert x1 - x0 == pytest.approx(2.25 * m)
    with pytest.raises(GearTrainError):
        worm_geometry(1.5, 1, 30, 3)


def test_belt_drive_length_and_ratio():
    bd = BeltDrive(teeth_1=20, teeth_2=40, belt_teeth=200)
    d1, d2 = 40 / math.pi, 80 / math.pi
    assert belt_length(bd.center_distance, d1, d2) == pytest.approx(400)
    # the pitch loop is exactly the belt length; teeth sit in pulley grooves
    lay = gt2_belt_layout(20, 40, bd.center_distance, 200)
    loop, s0 = lay["loop"], lay["s0"]
    assert loop.length == pytest.approx(400, abs=1e-9)
    teeth = [loop.at(s0 + 2.0 * k)[0] for k in range(200)]
    r1 = d1 / 2
    assert min(math.dist(p, (-r1, 0.0)) for p in teeth) == pytest.approx(0, abs=1e-9)
    on2 = [p for p in teeth if p[0] > bd.center_distance + 1]
    g2 = 2 * math.pi / 40
    for x, y in on2:
        a = math.atan2(y, x - bd.center_distance) - lay["pulley2_phase"]
        k = round(a / g2)
        assert a - k * g2 == pytest.approx(0, abs=1e-9)
    # GT2 section: land 0.254 inside the pitch line, teeth 0.75 deep
    _, land, teeth = gt2_belt_outlines(20, 40, bd.center_distance, 200)

    def near_pi(pts):
        return [
            r1 - math.hypot(x, y)
            for x, y in pts
            if x < 0 and abs(math.atan2(y, -x)) < math.radians(20)
        ]

    assert min(near_pi(land)) == pytest.approx(GT2_PLD, abs=1e-6)
    assert max(near_pi([p for t in teeth for p in t])) == pytest.approx(
        GT2_PLD + 0.75, abs=0.02
    )
    assert max(d for _, d in gt2_tooth_section()) == pytest.approx(0.75)
    bd.set_pose(360)
    assert bd.driven_angle_deg - math.degrees(bd.belt.pulley2_phase) == pytest.approx(
        180
    )
    assert _errors(bd) == []
    with pytest.raises(MechanismError):
        BeltDrive(teeth_1=40, teeth_2=40, belt_teeth=90)


def test_toggle_clamp_locks_over_centre():
    tc = ToggleClamp(handle_angle=-40)
    assert tc.toggle_angle == pytest.approx(30, abs=0.1)
    assert not tc.over_center
    low = tc.mechanical_advantage
    tc.set_pose(tc.toggle_angle - 0.5)
    assert tc.mechanical_advantage > 20 * low  # force grows toward the toggle
    tc.set_pose(33)
    assert tc.over_center and _errors(tc) == []


@pytest.mark.parametrize("deg", [10, 30, 60])
def test_scissor_lift_height(deg):
    sl = ScissorLift(stages=3, arm_length=120, lift_angle=deg)
    (x, y, z), _ = _world(sl.platform.anchor("a_top"), sl)
    assert z == pytest.approx(3 * 120 * math.sin(math.radians(deg)))
    assert sl.height == pytest.approx(z)
    assert _errors(sl) == []
    with pytest.raises(MechanismError):
        sl.set_pose(85)


def test_coupler_curve_matches_the_model():
    fb = FourBar(coupler_point=45, coupler_offset=25, crank_angle=0)
    curve = fb.coupler_curve(12)
    assert len(curve) == 12
    for deg, x, y in curve[:4]:
        fb.set_pose(deg)
        (px, py, _), _ = _world(fb.links["coupler"].anchor("p_top"), fb)
        assert (px, py) == pytest.approx((x, y), abs=1e-6)
    # rocker input: curve over the reachable range only
    pts = fourbar_coupler_curve(100, 70, 30, 80, (15, 0), samples=5)
    assert len(pts) == 5


def test_watt_linkage_midpoint_runs_straight():
    w = watt_linkage(50, 40)
    fb = FourBar(
        ground=w["ground"],
        crank=w["crank"],
        coupler=w["coupler"],
        rocker=w["rocker"],
        crank_angle=w["crank_angle_deg"],
        coupler_point=w["coupler_point"],
    )
    xs = []
    for d in (-10, -5, 0, 5, 10):
        fb.set_pose(w["crank_angle_deg"] + d)
        (x, y, _), _ = _world(fb.links["coupler"].anchor("p_top"), fb)
        # back to the classic frame (rockers horizontal): x stays constant
        phi = -math.radians(w["crank_angle_deg"])
        xs.append(x * math.cos(phi) - y * math.sin(phi))
    assert max(xs) - min(xs) < 0.2  # mm, over about +-9 mm of travel


def test_ratchet_pawl_rides_the_teeth():
    rp = RatchetPawl(teeth=12, tip_radius=30, tooth_depth=5)
    lifts = []
    for deg in range(0, 61, 3):
        rp.set_pose(deg)
        a = math.radians(rp.pawl_angle_deg)
        tx = rp._pivot[0] + rp._length * math.cos(a)
        ty = rp._pivot[1] + rp._length * math.sin(a)
        phi = math.atan2(ty, tx) - math.radians(deg)
        frac = (phi % (2 * math.pi / 12)) / (2 * math.pi / 12)
        r = math.hypot(tx, ty)
        if 1e-6 < frac < 1 - 1e-6:  # on a tooth back
            assert r == pytest.approx(ratchet_outline_radius(phi, 12, 30, 25), abs=1e-6)
        else:  # following a radial face down
            assert 25 - 1e-6 <= r <= 30 + 1e-6
        lifts.append(rp.pawl_lift)
    assert max(lifts) > 4.0 and min(lifts) < 1.0  # climbs a tooth, drops off
    assert _errors(rp) == []


def test_lead_screw_stage_threads_by_default():
    from cadbuildr.robotics.mechanisms import LeadScrewStage

    st = LeadScrewStage(with_thread=False)
    lead = getattr(st.screw, "lead", st.screw.pitch)
    assert st.lead == lead
    st.set_pose(-360)
    assert st.travel == pytest.approx(lead)  # one turn = one lead
    st = LeadScrewStage()
    ops = [type(o).__name__ for o in st.screw.operations]
    assert "Sweep" in ops  # the stdlib Thread macro expands to a helical sweep
