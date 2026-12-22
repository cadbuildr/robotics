"""Quadruped and hexapod: connect-only builds, one table poses both sides,
gaits play, and the robot rests on its lowest toes."""

import numpy as np
import pytest

import cadbuildr.robotics as r
from cadbuildr.foundation.compute_functions import tf_in_component
from cadbuildr.foundation.dag_utils import show_dag


def _pos(asm, anchor):
    return np.array(tf_in_component(anchor.frame, asm)[0])


def _clean(asm):
    assert [i for i in asm.check() if i["severity"] != "info"] == []
    assert show_dag(asm)["checks"] == []


@pytest.mark.parametrize(
    "cls,n_legs,n_servos", [(r.Quadruped, 4, 8), (r.Hexapod, 6, 18)]
)
def test_walkers_build_clean(cls, n_legs, n_servos):
    w = cls()
    _clean(w)
    assert len(w.legs) == n_legs
    servos = [c for c in w.components if c.name.value.startswith("hobby_servo")]
    assert len(servos) == n_servos


@pytest.mark.parametrize("cls", [r.Quadruped, r.Hexapod])
def test_rests_on_its_toes(cls):
    w = cls(pose="stand")
    zs = [_pos(w, t)[2] for t in w.toes()]
    assert min(zs) == pytest.approx(0.0, abs=1e-6)
    assert all(z > -1e-6 for z in zs)


def test_quadruped_one_table_poses_both_sides_mirrored():
    q = r.Quadruped(pose="straight", on_floor=False)
    q.set_leg_pose({"front_left": (20, 0), "front_right": (20, 0)})
    fl, fr = _pos(q, q.legs["front_left"].toe), _pos(q, q.legs["front_right"].toe)
    assert fl[0] == pytest.approx(fr[0]) and fl[2] == pytest.approx(fr[2])
    assert fl[1] == pytest.approx(-fr[1])
    hip = _pos(q, q.legs["front_left"].hip_servo.anchor("output"))
    assert fl[0] > hip[0]  # positive hip swings the foot forward


def test_quadruped_poses_and_gaits():
    q = r.Quadruped(pose="sit")
    assert q.leg_pose["rear_left"] == (-60.0, 90.0)
    rear = _pos(q, q.body.anchor("hip_rear_left"))[2]
    front = _pos(q, q.body.anchor("hip_front_left"))[2]
    assert rear < front  # sitting: the rear drops
    g = r.trot()
    q.play(g, 0)
    assert (
        q.leg_pose["front_left"]
        == q.leg_pose["rear_right"]
        != q.leg_pose["front_right"]
    )
    with pytest.raises(KeyError, match="unknown pose"):
        q.set_leg_pose("dance")
    t = r.Quadruped(gait="trot", frame=1)
    _clean(t)


def test_hexapod_coxa_swings_forward_on_both_sides():
    h = r.Hexapod(pose="flat", on_floor=False)
    before = {k: _pos(h, h.legs[k].toe) for k in ("l2", "r2")}
    h.set_leg_pose({"l2": (20, 0, 0), "r2": (20, 0, 0)})
    for k in ("l2", "r2"):
        assert _pos(h, h.legs[k].toe)[0] > before[k][0] + 5
    h.play(r.tripod(), 1)
    assert len(h.leg_pose["l1"]) == 3
