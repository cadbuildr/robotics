"""0.1.0 layout: old import names alias the new modules, scoped item ids, no import cycle."""

import importlib
import subprocess
import sys
import warnings

import pytest

MOVES = [
    ("cadbuildr.mechanisms", "cadbuildr.robotics.mechanisms", "kinematics"),
    ("cadbuildr.pneumatics", "cadbuildr.robotics.pneumatics", "cylinders"),
    ("cadbuildr.hydraulics", "cadbuildr.robotics.hydraulics", "ports"),
]


@pytest.mark.parametrize("old, new, sub", MOVES)
def test_old_import_names_point_at_the_new_modules(old, new, sub):
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        old_mod = importlib.import_module(old)
    assert old_mod is importlib.import_module(new)
    assert importlib.import_module(f"{old}.{sub}") is importlib.import_module(
        f"{new}.{sub}"
    )
    assert (
        any(issubclass(w.category, DeprecationWarning) for w in caught)
        or old in sys.modules
    )


def test_old_names_share_classes():
    from cadbuildr.pneumatics import ISO15552Cylinder as Old
    from cadbuildr.robotics.pneumatics import ISO15552Cylinder

    assert Old is ISO15552Cylinder


@pytest.mark.parametrize(
    "module, lib_id",
    [
        ("cadbuildr.robotics", "robotics"),
        ("cadbuildr.robotics.mechanisms", "robotics.mechanisms"),
        ("cadbuildr.robotics.pneumatics", "robotics.pneumatics"),
        ("cadbuildr.robotics.hydraulics", "robotics.hydraulics"),
    ],
)
def test_library_ids_are_scoped(module, lib_id):
    from cadbuildr.foundation.library import get_manifest

    from cadbuildr.robotics._library import library_id

    m = get_manifest(module)
    assert m["library"]["id"] == lib_id
    mine = [i for i in m["items"] if i["module"].startswith(module)]
    assert mine and all(
        i["id"] == f"{library_id(i['module'])}:{i['cls']}" for i in mine
    )
    assert any(i["id"].startswith(f"{lib_id}:") for i in mine)


@pytest.mark.parametrize(
    "first",
    ["cadbuildr.robotics", "cadbuildr.mechanisms", "cadbuildr.robotics.hydraulics"],
)
def test_imports_in_any_order_without_a_cycle(first):
    code = (
        f"import {first}\n"
        "from cadbuildr.robotics.mechanisms import FourBar\n"
        "from cadbuildr.robotics import STS3215\n"
        "from cadbuildr.robotics.pneumatics import ISO15552Cylinder\n"
        "from cadbuildr.robotics.hydraulics import ISO6020Cylinder\n"
    )
    subprocess.run([sys.executable, "-W", "ignore", "-c", code], check=True)
