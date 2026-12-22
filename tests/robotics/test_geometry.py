"""Geometry checks against the published dimensions (estimated extents —
the local test environment has no kernel, so these use the operation-level
bounding boxes and the profile helpers)."""

import math

import numpy as np
import pytest

import cadbuildr.robotics as r
from cadbuildr.robotics._geom import aabb, d_profile_points, spline_points
from cadbuildr.robotics.wheels import _tread_points


@pytest.mark.parametrize("name", sorted(r.SPLINES))
def test_spline_profile(name):
    sp = r.SPLINES[name]
    pts = np.array(spline_points(0, 0, sp["teeth"], sp["shaft_d"], sp["root_d"]))
    radii = np.hypot(pts[:, 0], pts[:, 1])
    assert len(pts) == 2 * sp["teeth"]
    assert radii.max() == pytest.approx(sp["shaft_d"] / 2)
    assert radii.min() == pytest.approx(sp["root_d"] / 2)
    assert sp["teeth"] == int(name.rstrip("T"))


def test_futaba_25t_major_diameter():
    assert r.SPLINES["25T"]["shaft_d"] == pytest.approx(5.92)


@pytest.mark.parametrize("d,flat", [(5.4, 3.7), (3.0, 2.5)])
def test_d_profile(d, flat):
    pts = np.array(d_profile_points(0, 0, d, flat))
    assert pts[:, 0].max() == pytest.approx(flat - d / 2)  # the flat
    assert pts[:, 0].min() == pytest.approx(-d / 2, abs=0.02)
    assert np.hypot(pts[:, 0], pts[:, 1]).max() == pytest.approx(d / 2)
    with pytest.raises(ValueError, match="flat"):
        d_profile_points(0, 0, d, d + 1)


@pytest.mark.parametrize("model", sorted(r.SERVOS))
def test_servo_height_matches_the_datasheet_stack(model):
    s = r.SERVOS[model]
    sp = r.SPLINES[s["spline"]]
    lo, hi = aabb(r.HobbyServo(model=model))
    assert lo[2] == pytest.approx(0.0)
    assert hi[2] == pytest.approx(s["body_h"] + s["boss_h"] + sp["shaft_h"])


@pytest.mark.parametrize("model", sorted(r.WHEELS))
def test_wheel_envelope_and_tread(model):
    w = r.WHEELS[model]
    lo, hi = aabb(r.Wheel(model=model))
    assert hi - lo == pytest.approx([w["d"], w["d"], w["w"]], abs=0.05)
    pts = np.array(_tread_points(w["d"], w["lugs"], w["groove"]))
    radii = np.hypot(pts[:, 0], pts[:, 1])
    assert radii.max() == pytest.approx(w["d"] / 2)
    assert radii.min() == pytest.approx(w["d"] / 2 - w["groove"])
    assert len(pts) == 4 * w["lugs"]


@pytest.mark.parametrize("helix", [0.0, 45.0])
def test_roller_profile_lies_on_the_wheel_cylinder(helix):
    from cadbuildr.robotics.wheels import roller_envelope

    R, rd = 32.5, 65 * (0.16 if helix == 0 else 0.18)
    rc = R - rd / 2
    for s in (0.0, 4.0, 8.0, 12.0):
        assert roller_envelope(s, R, rc, helix) == pytest.approx(R, abs=0.03)


def test_rollers_cover_the_rim():
    m = r.MecanumWheel()  # 12 rollers at 45 deg
    pitch = 2 * math.pi * 32.5 / 12
    assert m.roller_length * math.cos(math.radians(45)) >= pitch
    o = r.OmniWheel()  # 2 rows x 6, half a pitch apart
    assert 2 * o.roller_length >= 2 * math.pi * 32.5 / 6
    lo, hi = aabb(o)
    assert hi[0] - lo[0] == pytest.approx(65.0, abs=2.0)


def test_roller_edge_cases_raise():
    with pytest.raises(r.RollerError, match="more rollers"):
        r.MecanumWheel(rollers=6)
    with pytest.raises(r.RollerError, match="too thin"):
        r.OmniWheel(rows=1, rollers=6)
    with pytest.raises(r.RollerError, match="narrow"):
        r.OmniWheel(model="N20 34x7")


@pytest.mark.parametrize(
    "model,n", [("SG90", 2), ("MG90S", 2), ("MG996R", 4), ("DS3218", 4)]
)
def test_ear_hole_pattern(model, n):
    spec = r.SERVOS[model]
    s = r.HobbyServo(model=model)
    holes = s.group("ears")
    assert len(holes) == n
    xy = sorted(
        (round(h.anchor.frame.position[0], 3), round(h.anchor.frame.position[1], 3))
        for h in holes
    )
    assert xy[-1][0] - xy[0][0] == pytest.approx(spec["ear_pitch"])
    if n == 4:
        assert xy[1][1] - xy[0][1] == pytest.approx(10.0)  # 10 mm across the case


def test_mecanum_hands_differ():
    with pytest.raises(ValueError, match="hand"):
        r.MecanumWheel(hand="up")
    assert r.MecanumWheel(hand="left").hand != r.MecanumWheel(hand="right").hand


def test_round4_horn_on_the_femur_bolt_circle():
    h = r.ServoHorn(style="round4")
    pts = [a for a in h.anchors if a.name.value.startswith("arm_")]
    for a in pts:
        x, y, _ = a.frame.position
        assert math.hypot(x, y) == pytest.approx(5.6)
        assert math.degrees(math.atan2(y, x)) % 90 == pytest.approx(45)
