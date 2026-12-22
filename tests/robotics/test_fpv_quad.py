"""Brushless motors, the freestyle frame and the complete FPV quad."""

import pytest

from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.robotics import (
    BRUSHLESS,
    FREESTYLE_FRAMES,
    BrushlessMotor,
    FreestyleFrame,
    brushless_spec,
    frame_spec,
    quad_build,
)
from cadbuildr.robotics.brushless import motor_screw_length
from cadbuildr.robotics.drones import frame_levels


def _issues(obj):
    return [c for c in show_dag(obj).get("checks", []) if c["severity"] != "info"]


def _world(asm, obj, name):
    from cadbuildr.foundation.compute_functions import tf_in_component

    anchor = next(a for a in obj.anchors if a.name.value == name)
    pos, _ = tf_in_component(anchor.frame, asm)
    return [float(v) for v in pos]


def test_brushless_catalogue_is_sourced():
    f60 = brushless_spec("tmotor-f60-pro-v")
    assert (f60["stator_d"], f60["stator_h"]) == (22.0, 7.5)
    assert (f60["bell_d"], f60["height"]) == (26.8, 31.7)
    assert (f60["slots"], f60["poles"]) == (12, 14)
    emax = brushless_spec("emax-eco-ii-2207")
    assert emax["shaft_d"] is None and emax["shaft_d_EST"] == 4.0
    with pytest.raises(KeyError):
        brushless_spec("nope")
    assert set(BRUSHLESS) == {"tmotor-f60-pro-v", "emax-eco-ii-2207"}


def test_motor_screw_never_reaches_the_stator():
    # 6 mm arm + 2.2 mm base: the longest stocked M3 that stays in the base
    assert motor_screw_length(6.0, 2.2) == 8
    assert motor_screw_length(5.0, 2.4) == 8


@pytest.mark.parametrize("sku", sorted(BRUSHLESS))
def test_brushless_motor_builds_clean(sku):
    m = BrushlessMotor(sku)
    assert _issues(m) == []
    assert m.interface("mount") is not None
    assert m.interface("prop_shaft") is not None


def test_freestyle_frame_levels():
    f = frame_spec("tbs-source-one-v5")
    assert f["wheelbase"] == 226.0 and f["arm_t"] == 6.0
    lv = frame_levels("tbs-source-one-v5")
    assert lv["top_under"] - lv["deck"] == pytest.approx(30.0)  # standoff [S95]
    fr = FreestyleFrame("tbs-source-one-v5")
    assert _issues(fr) == []
    assert list(FREESTYLE_FRAMES) == ["tbs-source-one-v5"]


def test_quad_build_overrides():
    b = quad_build("5in", motor="emax-eco-ii-2207")
    assert b["motor"] == "emax-eco-ii-2207"
    with pytest.raises(KeyError):
        quad_build("5in", wings="x")
    with pytest.raises(KeyError):
        quad_build("7in")


@pytest.fixture(scope="module")
def quad():
    pytest.importorskip("cadbuildr.electronics.fpv")
    pytest.importorskip("cadbuildr.fluids")
    from cadbuildr.robotics import FPVQuad

    return FPVQuad("5in")


def test_fpv_quad_is_complete_and_clean(quad):
    assert _issues(quad) == []
    assert len(quad.motors) == 4 and len(quad.props) == 4
    assert quad.stack_screw_length == 30
    assert quad.battery.spec["size"] == (75.0, 38.0, 38.0)


def test_fpv_quad_xt60s_meet(quad):
    """The stack's pigtail XT60 ends where the pack's XT60 is."""
    s = _world(quad, quad.stack, "xt60")
    b = _world(quad, quad.battery, "xt60")
    assert s == pytest.approx(b, abs=1e-3)


def test_fpv_quad_camera_sits_between_the_side_plates(quad):
    x, y, z = _world(quad, quad.camera, "side_left")
    assert x == pytest.approx(51.0, abs=0.5)  # camera_x_EST
    assert abs(y) == pytest.approx(9.5, abs=1e-3)  # 19 mm body [S98]


@pytest.mark.parametrize("upto", ["frame", "motors", "props", "stack", "radios"])
def test_fpv_quad_build_steps(upto):
    pytest.importorskip("cadbuildr.electronics.fpv")
    pytest.importorskip("cadbuildr.fluids")
    from cadbuildr.robotics import FPVQuad

    q = FPVQuad("5in", upto=upto)
    assert q.step == upto
    assert _issues(q) == []


# --- clearances: nothing in a prop's swept disc, the pack inside the motors


def _rot(q):
    w, x, y, z = (float(v) for v in q)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def _pose(asm, obj, name):
    """World position and z axis of an anchor."""
    from cadbuildr.foundation.compute_functions import tf_in_component

    anchor = next(a for a in obj.anchors if a.name.value == name)
    pos, q = tf_in_component(anchor.frame, asm)
    m = _rot(q)
    return [float(v) for v in pos], [m[0][2], m[1][2], m[2][2]]


def _props(quad):
    """(axis x, y, prop-plane top z) per prop, and the prop radius."""
    from cadbuildr.fluids.propeller import PROP_SKUS

    hub_h = quad.build_["prop_hub"][1]
    radius = PROP_SKUS[quad.build_["prop"]]["diameter"] / 2.0
    out = []
    for m in quad.motors:
        (x, y, z), _ = _pose(quad, m, "prop_shaft")
        out.append((x, y, z + hub_h))
    return out, radius


def _clear_of_props(quad, points, *, above_ok):
    """Worst clearance (mm) of rods [(point, radius)] from every prop
    disc edge; a point above the prop plane counts as clear if
    ``above_ok``."""
    props, R = _props(quad)
    worst = float("inf")
    for (px, py, pz), r in points:
        for ax, ay, top in props:
            if above_ok and pz - r > top + 2.0:
                continue
            worst = min(worst, ((px - ax) ** 2 + (py - ay) ** 2) ** 0.5 - r - R)
    return worst


def _rod(base, axis, length, radius_at, n=40):
    return [
        ([b + a * s for b, a in zip(base, axis)], radius_at(s))
        for s in (length * i / n for i in range(n + 1))
    ]


def test_vtx_antenna_stays_out_of_every_prop_disc(quad):
    """In plan view, the whole lollipop (head included) is > 5 mm outside
    every prop's swept disc: it cannot be hit even at full flex."""
    from cadbuildr.electronics.fpv import VTX_ANTENNAS

    a = VTX_ANTENNAS[quad.build_["antenna"]]
    grip = 12.0
    (px, py, pz), z = _pose(quad, quad.vtx_antenna, "mount")
    axis = [-v for v in z]  # the grip anchor faces down the stem
    base = [p - grip * v for p, v in zip((px, py, pz), axis)]
    L, head = a["length"], a["head_h_EST"]
    rod = _rod(
        base, axis, L, lambda s: a["d"] / 2 if s >= L - head else a["stem_d_EST"] / 2
    )
    assert _clear_of_props(quad, rod, above_ok=False) > 5.0
    assert axis[2] > 0.9  # leans back, not over the props


def test_rx_antenna_tubes_form_a_v_clear_of_the_props(quad):
    assert len(quad.rx_tubes) == 2
    ends = []
    for tube in quad.rx_tubes:
        base, z = _pose(quad, tube, "base")
        axis = [-v for v in z]
        assert axis[2] > 0.7  # up, not lying along an arm
        assert axis[0] < 0  # back
        rod = _rod(base, axis, tube.length, lambda s: 1.5)
        assert _clear_of_props(quad, rod, above_ok=True) > 5.0
        ends.append((base, axis))
    (b0, a0), (b1, a1) = ends
    assert b0[1] * b1[1] < 0  # one per side
    assert a0[1] * b0[1] > 0 and a1[1] * b1[1] > 0  # splayed outward: a V


def test_battery_sits_inside_the_motor_rectangle(quad):
    """The pack (and its XT60) stays between the motors, centred or a
    little forward, never over a rear prop."""
    L, W, _ = quad.battery.size
    (cx, cy, _), _ = _pose(quad, quad.battery, "bottom")
    props, R = _props(quad)
    mx = min(abs(x) for x, _, _ in props)
    my = min(abs(y) for _, y, _ in props)
    assert 0.0 <= cx <= 15.0 and abs(cy) < 1e-6
    assert cx + L / 2 < mx and cx - L / 2 > -mx and W / 2 < my
    (xx, _, _), _ = _pose(quad, quad.battery, "xt60")
    assert -mx < xx < cx - L / 2
    # no corner of the pack inside a rear prop's disc (plan view)
    for sx in (-1, 1):
        for sy in (-1, 1):
            corner = (cx + sx * L / 2, sy * W / 2)
            for ax, ay, _ in props:
                assert ((corner[0] - ax) ** 2 + (corner[1] - ay) ** 2) ** 0.5 > R


def test_battery_offset_keeps_the_xt60s_mated():
    pytest.importorskip("cadbuildr.electronics.fpv")
    pytest.importorskip("cadbuildr.fluids")
    from cadbuildr.robotics import FPVQuad

    q = FPVQuad("5in", battery_x=0.0)
    assert _world(q, q.stack, "xt60") == pytest.approx(
        _world(q, q.battery, "xt60"), abs=1e-3
    )


def test_strap_slots_clear_the_standoff_holes():
    from cadbuildr.robotics.drones import STRAP_X

    f = frame_spec("tbs-source-one-v5")
    for sx in STRAP_X:
        for so_x, _ in f["standoffs_EST"]:
            # 18 mm slot, 3.2 wide, vs an M3 clearance hole
            assert abs(sx - so_x) > 9.0 + 1.6 + 1.7
