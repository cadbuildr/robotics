"""Servo-frame servos: the envelope contract joint builders (cadbuildr-motion) read."""

import dataclasses

import pytest
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.library import get_manifest

from cadbuildr.robotics import DynamixelX330, STS3215, ServoEnvelope

FIELDS = {f.name for f in dataclasses.fields(ServoEnvelope)}


@pytest.mark.parametrize("cls", [STS3215, DynamixelX330], ids=lambda c: c.__name__)
def test_envelope_contract(cls):
    e = cls.ENVELOPE
    assert FIELDS <= set(vars(e))
    assert e.x_long < 0 < e.x_short and e.half_width > 0
    assert e.back_face < 0 < e.output_face
    assert e.body_half_height <= e.output_face
    spec = cls.VARIANTS[cls.DEFAULT_VARIANT]
    assert (
        spec.part_number and spec.mass_g > 0 and spec.datasheet.startswith("https://")
    )


@pytest.mark.parametrize("cls", [STS3215, DynamixelX330], ids=lambda c: c.__name__)
def test_builds_with_default_or_none_variant(cls):
    assert show_dag(cls())["DAG"]
    assert cls(None).variant == cls.DEFAULT_VARIANT  # motion passes variant=None


def test_unknown_variant_fails_loudly():
    with pytest.raises(KeyError, match="C001"):
        STS3215("C999")


def test_idler_boss_only_where_the_servo_has_one():
    assert STS3215.ENVELOPE.idler_d == 6.0  # 676ZZ 6x10x3 bore
    assert DynamixelX330.ENVELOPE.idler_d == 0.0


def test_ids_are_scoped_to_robotics():
    ids = {i["id"] for i in get_manifest("cadbuildr.robotics")["items"]}
    assert {"robotics:STS3215", "robotics:DynamixelX330"} <= ids
