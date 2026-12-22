"""RC receivers and receiver packs: published envelopes."""

import pytest

from cadbuildr.foundation.dag_utils import show_dag

from cadbuildr.robotics._geom import aabb
from cadbuildr.robotics.rc import RC_RECEIVERS, RCReceiver, ReceiverPack


@pytest.mark.parametrize("model", list(RC_RECEIVERS))
def test_receiver_case_is_the_listing(model):
    rx = RCReceiver(model)
    s = RC_RECEIVERS[model]
    lo, hi = aabb(rx)
    assert hi[2] - lo[2] == pytest.approx(s["body_h"])
    assert hi[1] - lo[1] == pytest.approx(s["body_w"])
    assert (
        len([a for a in rx.anchors if a.name.value.startswith("ch_")]) == s["channels"]
    )
    assert show_dag(rx)


def test_receiver_pack_is_four_aaa_cells():
    p = ReceiverPack("4xAAA 2x2")
    assert p.width == pytest.approx(2 * 10.5 + 0.6)
    assert p.length == pytest.approx(44.5 + 0.6)
    assert p.volts == 4.8 and p.mass_g == pytest.approx(48.0)
    flat = ReceiverPack("4xAAA flat")
    assert flat.width == pytest.approx(4 * 10.5 + 0.6)
    assert show_dag(p)


def test_folded_lead_stays_within_a_few_mm_of_the_pack():
    from cadbuildr.robotics.rc import LEAD_BEND_EST

    flat = ReceiverPack("4xAAA 2x2", lead_length=40)
    folded = ReceiverPack("4xAAA 2x2", lead_length=40, folded=True)
    assert flat.front_x == pytest.approx(-flat.length / 2.0 - 40.0)
    assert -folded.length / 2.0 - LEAD_BEND_EST - 1.0 < folded.front_x
    show_dag(folded)
