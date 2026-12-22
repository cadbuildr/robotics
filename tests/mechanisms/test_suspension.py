"""Coilover sized from the sources (bikes / suspension map §5, §9.3 #1-#4)."""

import pytest

from cadbuildr.robotics.mechanisms.suspension import (
    EYE_BORE,
    EYE_WIDTH,
    LBIN_TO_NMM,
    SHOCK_SIZES,
    SPRING_ENVELOPE_OD,
    Coilover,
    ShockError,
    solve_wire,
)


def _world_bounds(asm):
    import numpy as np
    from cadbuildr.foundation.interference import _walk

    out = {}
    for leaf in _walk(asm)[0]:
        pts = np.vstack([b.corners() for b in leaf.world_boxes])
        out[leaf.path] = (pts.min(0), pts.max(0))
    return out


def test_eye_is_12_7_wide_with_a_15_bore():  # #1
    assert (EYE_WIDTH, EYE_BORE) == (12.7, 15.0)
    b = _world_bounds(Coilover(hardware_width=30.0))
    c = Coilover(hardware_width=30.0)
    assert c.hardware_width == 30.0 and c.interface("eye_lower_face") is not None
    rlo, rhi = b["reducers_lower"]
    assert rhi[0] - rlo[0] == pytest.approx(30.0)  # clevis gap = reducer width


def test_shaft_eye_is_centred_on_the_shaft_with_a_transverse_bore():
    """The upper eye sits on the shaft end, its bore axis (X) across the
    shaft axis (Z) and centred on it; the spring collar is below it."""
    import numpy as np
    from cadbuildr.foundation.interference import estimate_part_extents

    from cadbuildr.robotics.mechanisms.suspension import EYE_OD, SHAFT_D

    shaft = Coilover(size="210x50").shaft
    boxes = []
    for b in estimate_part_extents(shaft).boxes:
        pts = b.corners()
        boxes.append((pts.min(0), pts.max(0)))
    eye = [
        bx
        for bx in boxes
        if bx[1][0] - bx[0][0] == pytest.approx(EYE_WIDTH)
        and bx[1][2] - bx[0][2] == pytest.approx(EYE_OD)
    ]
    rod = [
        bx
        for bx in boxes
        if bx[1][1] - bx[0][1] == pytest.approx(SHAFT_D)
        and bx[1][2] - bx[0][2] > 2 * EYE_OD
    ]
    assert len(eye) == 1 and len(rod) == 1
    (elo, ehi), (rlo, rhi) = eye[0], rod[0]
    centre = lambda lo, hi: (lo + hi) / 2  # noqa: E731
    # bore along X, centred on the shaft axis (x = y = 0) at the shaft end
    assert centre(elo, ehi) == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    assert centre(rlo, rhi)[:2] == pytest.approx([0.0, 0.0], abs=1e-9)
    assert ehi[1] - elo[1] == pytest.approx(EYE_OD)  # round across Y and Z
    assert ehi[2] - elo[2] == pytest.approx(EYE_OD)
    assert rhi[2] == pytest.approx(-EYE_OD / 2 + 1.0)  # rod starts under the eye
    assert np.all(rlo[2] < elo[2])


def test_full_metric_grid_trunnion_and_imperial():  # #2
    eyelet = [
        k
        for k, v in SHOCK_SIZES.items()
        if v["mount"] == "eyelet" and "x" in k and '"' not in k
    ]
    trunnion = [k for k, v in SHOCK_SIZES.items() if v["mount"] == "trunnion"]
    assert len(eyelet) == 16 and len(trunnion) == 16
    assert (
        SHOCK_SIZES["250x75"]["stroke"] == 75
        and SHOCK_SIZES["185x50 trunnion"]["eye"] == 185
    )
    for k in trunnion:  # 25 mm shorter than the eyelet shock of the same stroke
        s = SHOCK_SIZES[k]["stroke"]
        assert SHOCK_SIZES[f"{SHOCK_SIZES[k]['eye'] + 25:g}x{s:g}"]["stroke"] == s
    assert SHOCK_SIZES['8.5x2.5"']["eye"] == 216
    Coilover(size="250x75", travel=75.0)
    Coilover(size="185x50 trunnion", travel=25.0)


@pytest.mark.parametrize("size", ["190x45", "210x50", "230x60", "250x75", '8.5x2.5"'])
def test_spring_by_rate_and_stroke_inside_the_envelope(size):  # #3 #4
    c = Coilover(size=size, spring_rate=450)
    spec = c.spring_spec
    assert spec["label"] >= c.stroke  # the label covers the stroke [D8]
    assert abs(c.spring_rate_lbin - 450) <= 12.5
    assert c.spring_od == pytest.approx(38.3 + 2 * spec["d"])  # Sprindex ID
    assert c.spring_od <= SPRING_ENVELOPE_OD


def test_brand_id_and_unknowns():
    with pytest.raises(ShockError, match="free_length"):
        Coilover(brand="Fox")
    fox = Coilover(brand="Fox", free_length=126.0)
    assert fox.spring_od == pytest.approx(35.2 + 2 * fox.spring_spec["d"])
    with pytest.raises(ShockError, match="ID is unknown"):
        Coilover(brand="RockShox")
    with pytest.raises(ShockError, match="no wire"):
        solve_wire(5000 * LBIN_TO_NMM, 38.3, 126.0, 52.0)


def test_sag_and_rate_pick():
    r = Coilover.rate_for(80, 2.6, 55, sag=0.27)
    c = Coilover(size="210x55", spring_rate=r)
    assert 0.24 <= c.sag(80, 2.6) <= 0.31
