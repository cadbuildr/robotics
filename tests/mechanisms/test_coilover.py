"""The coilover: poses, spring force and shaft travel."""

import math

import pytest

from cadbuildr.robotics.mechanisms import Coilover
from cadbuildr.robotics.mechanisms.kinematics import MechanismError


def test_coilover_poses():
    top, bottom = Coilover(travel=0.0), Coilover(travel=50.0)
    assert top.eye_to_eye - bottom.eye_to_eye == pytest.approx(50.0)
    assert top.spring_length - bottom.spring_length == pytest.approx(50.0)
    assert bottom.spring_force == pytest.approx(
        top.spring_force + 50.0 * top.spring_rate
    )
    assert not math.isnan(top.spring_rate) and top.spring_rate > 0
    with pytest.raises(MechanismError, match="outside"):
        Coilover(travel=60.0)


def _world_bounds(asm):
    """{part path: (lo, hi)} world AABB of every placed part."""
    import numpy as np
    from cadbuildr.foundation.interference import _walk

    out = {}
    for leaf in _walk(asm)[0]:
        pts = np.vstack([b.corners() for b in leaf.world_boxes])
        out[leaf.path] = (pts.min(0), pts.max(0))
    return out


def test_coilover_shaft_stays_in_the_body_and_clears_the_eye():
    from cadbuildr.robotics.mechanisms.suspension import (
        EYE_OD,
        SHAFT_END_CLEARANCE,
        SHAFT_GUIDE,
        SHOCK_SIZES,
    )

    for size, c in SHOCK_SIZES.items():
        top, bottom = Coilover(size=size, travel=0.0), Coilover(
            size=size, travel=c["stroke"]
        )
        assert top.shaft_in_body >= SHAFT_GUIDE  # not detached at top-out
        assert bottom.shaft_end_z == pytest.approx(EYE_OD / 2 + SHAFT_END_CLEARANCE)
