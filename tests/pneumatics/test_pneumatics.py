"""cadbuildr-pneumatics: dimensions against the cited standards / datasheets,
interfaces, checks, vendor part numbers, manifest."""

from __future__ import annotations

import math

import pytest

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.compute_functions import tf_in_component
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.interfaces import IncompatibleInterfaces
from cadbuildr.foundation.library import evaluate, get_manifest

import cadbuildr.robotics.pneumatics as pn
from cadbuildr.robotics.pneumatics import (
    ClevisPin,
    CompactCylinder,
    CylinderCap,
    FlangeMounting,
    FootMounting,
    FRLUnit,
    ISO15552Cylinder,
    PartNumberError,
    PickAndPlaceAxis,
    PneumaticTube,
    PushInFitting,
    PushInFittingBody,
    RodClevis,
    RodEye,
    RoundCylinder,
    Silencer,
    SolenoidValveEnvelope,
    StrokeError,
    SwivelFlange,
    ThreadMismatch,
    TrunnionFlange,
    TrunnionSupport,
    TubeBend,
    TubeSizeMismatch,
    UnknownSize,
    ValveManifold,
    ValveOnSubBase,
    air_consumption,
    buckling_check,
    check_thread_pair,
    cylinder_force,
    from_part_number,
    parse_part_number,
    thread_spec,
)
from cadbuildr.robotics.pneumatics._geom import DENSITY, bbox_of
from cadbuildr.robotics.pneumatics.tables import (
    ADN,
    DSNU,
    HNC,
    ISO8139,
    ISO8140,
    ISO15552,
    KQ2H,
    KQ2L,
    TUBING,
)

pytestmark = pytest.mark.filterwarnings("ignore")


def world(asm, part, anchor):
    """(position, +Z axis) of a part's anchor in the assembly frame."""
    t, q = tf_in_component(part.anchor(anchor).frame, asm)
    w, x, y, z = q
    zax = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return [round(v, 4) for v in t], [round(v, 4) for v in zax]


def errors(issues):
    return [i for i in issues if i["severity"] == "error"]


# --------------------------------------------------------------------------- #
# Manifest / registry
# --------------------------------------------------------------------------- #


def test_manifest_lists_every_item_and_toolbar_covers_them():
    m = get_manifest("cadbuildr.robotics.pneumatics")
    assert "errors" not in m, m.get("errors")
    ids = {i["id"] for i in m["items"]}
    assert (
        "robotics.pneumatics:ISO15552Cylinder" in ids
        and "robotics.pneumatics:PushInFitting" in ids
    )
    listed = {i for s in m["toolbar"]["sections"] for i in s["items"]}
    assert ids == listed
    assert m["toolbar"]["tab"] == "Pneumatics"


def _configs():
    m = get_manifest("cadbuildr.robotics.pneumatics")
    out = []
    for item in m["items"]:
        for cfg in item.get("configurations") or []:
            out.append((item["id"], cfg["name"], cfg["values"]))
    return out


@pytest.mark.parametrize(
    "item,name,inputs", _configs(), ids=lambda v: str(v) if isinstance(v, str) else None
)
def test_every_configuration_builds(item, name, inputs):
    res = evaluate({"item": item, "inputs": inputs})
    assert res["ok"], res.get("error")


def test_evaluate_finds_items_by_library_id():
    res = evaluate(
        {
            "item": "robotics.pneumatics:RoundCylinder",
            "inputs": {"bore": 25, "stroke": 40},
        }
    )
    assert res["ok"], res.get("error")


# --------------------------------------------------------------------------- #
# ISO 15552
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("bore", sorted(ISO15552))
def test_iso15552_overall_dimensions(bore):
    d = ISO15552[bore]
    c = ISO15552Cylinder(bore=bore, stroke=100)
    assert c.body_length == pytest.approx(d["L8"] + 100)
    # rod shoulder at ZJ + stroke from the rear face when retracted (ZJ = L8 + WH)
    pos, z = world(c, c.piston_rod, "rod_end")
    assert pos[2] == pytest.approx(d["L8"] + 100 + d["WH"], abs=1e-6)
    assert z == pytest.approx([0, 0, 1], abs=1e-6)
    assert (
        abs(d["L8"] + d["WH"] - d["ZJ"]) <= 1.0
    )  # table self-consistent (ZJ tolerance +1.8)
    # end caps are the E square, the front spigot B x VA
    lo, hi = bbox_of(c.front_cap)
    assert hi[0] - lo[0] == pytest.approx(d["E"]) and hi[2] == pytest.approx(d["VA"])
    # TG pattern of RT threads, BG deep, on both caps
    for cap in (c.front_cap, c.rear_cap):
        rt = [t for t in cap.threads if t.anchor.startswith("thread_")]
        assert len(rt) == 4 and all(
            t.designation == d["RT"] and t.length == d["BG"] for t in rt
        )
    # ports EE at PL from each end face, on top
    pos, z = world(c, c.rear_cap, "port")
    assert pos == pytest.approx(
        [0, d["E"] / 2, d["PL"]], abs=1e-6
    ) and z == pytest.approx([0, 1, 0], abs=1e-6)
    pos, _ = world(c, c.front_cap, "port")
    assert pos[2] == pytest.approx(d["L8"] + 100 - d["PL"])
    # rod thread KK, A long, recorded with ISO 68-1 diameters
    kk = c.piston_rod.threads[0]
    spec = thread_spec(d["KK"])
    assert (kk.designation, kk.length, kk.kind) == (
        spec.designation,
        d["A"],
        "external",
    )
    assert kk.minor == pytest.approx(spec.major - 1.22687 * spec.pitch, abs=1e-3)


def test_tg_pattern_positions():
    c = CylinderCap(bore=63, end="front")
    g = ISO15552[63]["TG"] / 2
    asm = Assembly()
    asm.ground(c)
    pts = sorted(
        tuple(abs(v) for v in world(asm, c, f"thread_{i}")[0][:2]) for i in range(4)
    )
    assert all(p == pytest.approx((g, g)) for p in pts)


@pytest.mark.parametrize("bore,festo", [(50, (1178, 990)), (125, (7363, 6881))])
def test_force_matches_festo_dsbc_datasheet(bore, festo):
    """Festo DSBC data sheets: theoretical force at 6 bar, advance / return."""
    c = ISO15552Cylinder(bore=bore, stroke=50, pressure_bar=6)
    assert c.forces["extend_n"] == pytest.approx(festo[0], abs=1)
    assert c.forces["retract_n"] == pytest.approx(festo[1], abs=1)


@pytest.mark.parametrize("bore,per10", [(50, 25), (125, 63)])
def test_moving_mass_per_stroke_matches_festo(bore, per10):
    """Festo DSBC: additional moving mass per 10 mm stroke (piston rod)."""
    a = ISO15552Cylinder(bore=bore, stroke=100).piston_rod.mass_kg
    b = ISO15552Cylinder(bore=bore, stroke=110).piston_rod.mass_kg
    assert (b - a) * 1000 == pytest.approx(per10, rel=0.03)


def test_rod_volume_is_exact_for_a_plain_rod():
    rod = pn.PistonRod(
        rod=20, thread="M16x1.5", length=200, piston_d=50, piston_width=20
    )
    r = 10.0
    chamfer = math.pi * (0.5 * (r**2 + r * 9.5 + 9.5**2) / 3 - r * r * 0.5)
    piston = math.pi * 24.8**2 * 20 - 2 * math.pi * (24.8**2 - 23.8**2) * 2.0
    thread = rod.volume_mm3 - (math.pi * r * r * 180 + chamfer + piston)
    assert piston > 0 and 0 < thread < math.pi * 8**2 * rod.thread_length


def test_stroke_position_drives_the_slider():
    c = ISO15552Cylinder(bore=32, stroke=200, stroke_position=150)
    assert c.rod_joint is not None
    pos, _ = world(c, c.piston_rod, "rod_end")
    assert pos[2] == pytest.approx(ISO15552[32]["L8"] + 200 + ISO15552[32]["WH"] + 150)
    moves = [i for i in c.check() if i["code"] == "moves"]
    assert moves and moves[0]["delta"]["dof"]["offset"] == 150
    dag = show_dag(c)
    names = dag["serializableNodes"]
    sid = (
        names["SliderJoint"] if isinstance(names, dict) else names.index("SliderJoint")
    )
    sliders = [n for n in dag["DAG"].values() if n.get("type") == sid]
    assert sliders
    with pytest.raises(StrokeError):
        ISO15552Cylinder(bore=32, stroke=100, stroke_position=101)
    with pytest.raises(StrokeError):
        ISO15552Cylinder(bore=32, stroke=0)
    with pytest.raises(UnknownSize, match="choose from"):
        ISO15552Cylinder(bore=45)


def test_buckling_check_via_checks_hook():
    ok = ISO15552Cylinder(bore=32, stroke=100)
    assert not errors(ok.check())
    long = ISO15552Cylinder(bore=32, stroke=1500, mounting="fixed-free", load_n=1500)
    found = [i for i in long.check() if i["code"] == "pneumatics.buckling"]
    assert found and found[0]["severity"] == "error" and found[0]["fix"]
    assert any(i["code"] == "pneumatics.buckling" for i in show_dag(long)["checks"])
    # Euler: F = pi^2 E I / (K L)^2, rod 12, L = 1525, K = 2
    r = buckling_check(12, 1525, 1500, "fixed-free", 1.0)
    I = math.pi * 12**4 / 64
    assert r["euler_n"] == pytest.approx(math.pi**2 * 210000 * I / (2 * 1525) ** 2)


# --------------------------------------------------------------------------- #
# ISO 6432 / CJ2 / ISO 21287
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("bore", sorted(DSNU))
def test_iso6432_dimensions(bore):
    d = DSNU[bore]
    c = RoundCylinder(bore=bore, stroke=50, stroke_position=50)
    pos, _ = world(c, c.piston_rod, "rod_end")
    assert pos[2] == pytest.approx(
        d["ZJ"] + 50 + 50
    )  # ZJ = L2 + WF (+stroke, + position)
    assert d["ZJ"] == pytest.approx(d["L2"] + d["WF"])
    nose = [t for t in c.body.threads if t.anchor == "nose"][0]
    assert (nose.designation, nose.length) == (
        thread_spec(d["BE"]).designation,
        d["BF"],
    )
    lo, hi = bbox_of(c.body)
    assert hi[2] == pytest.approx(d["L2"] + 50) and lo[2] == pytest.approx(-d["L"])
    # rear eye: pin centre XC - ZJ behind the rear face, bore CD
    pos, z = world(c, c.body, "rear_eye")
    assert pos[2] == pytest.approx(-(d["XC"] - d["ZJ"])) and abs(z[0]) == pytest.approx(
        1
    )


def test_smc_cj2_round_cylinder():
    c = from_part_number("CJ2B16-50")
    assert c.series == "SMC CJ2"
    pos, _ = world(c, c.piston_rod, "rod_end")
    assert pos[2] == pytest.approx(75 + 50)  # SMC CJ2 Z + stroke (retracted)
    assert "rear_eye" not in [i.anchor.name.value for i in c.body.interfaces]


@pytest.mark.parametrize("bore", sorted(ADN))
def test_iso21287_compact(bore):
    d = ADN[bore]
    c = CompactCylinder(bore=bore, stroke=25)
    assert c.body.length == pytest.approx(d["ZA"] + 25)
    pos, _ = world(c, c.piston_rod, "rod_end")
    assert pos[2] == pytest.approx(d["ZA"] + 25 + d["WH"])
    for face in ("front", "rear"):
        holes = c.body.group(f"{face}_threads")
        assert len(holes) == 4
    female = c.piston_rod.threads[0]
    assert (
        female.kind == "internal"
        and female.designation == d["KF"]
        and female.length == d["AF"]
    )
    male = CompactCylinder(bore=bore, stroke=25, rod_end="male").piston_rod.threads[0]
    assert male.kind == "external" and male.length == d["A"]


# --------------------------------------------------------------------------- #
# Mountings and rod ends
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "make,rel",
    [
        (lambda: FootMounting(32), 0.15),
        (lambda: FootMounting(63), 0.25),
        (lambda: FlangeMounting(32), 0.2),
        (lambda: SwivelFlange(32, "eye"), 0.15),
        (lambda: TrunnionSupport(12), 0.15),
        (lambda: TrunnionFlange(32), 0.3),
    ],
)
def test_mounting_mass_close_to_festo_datasheet(make, rel):
    m = make()
    assert m.mass_kg * 1000 == pytest.approx(m.datasheet_mass_g, rel=rel)


def test_foot_mounting_dimensions_and_connect():
    f = HNC[50]
    asm = Assembly()
    c = ISO15552Cylinder(bore=50, stroke=100)
    asm.ground(c)
    foot = FootMounting(50)
    asm.connect(foot.interface("cylinder"), c.interface("rear_mount"))
    lo, hi = bbox_of(foot)
    assert (
        hi[0] - lo[0] == pytest.approx(f["US"])
        and lo[1] == pytest.approx(-f["AH"])
        and lo[2] == pytest.approx(-f["AU"])
    )
    # SA: overall length over two feet = L8 + stroke + 2 AU
    assert ISO15552[50]["L8"] + 2 * f["AU"] == pytest.approx(f["SA"])
    base, z = world(asm, foot, "base")
    assert base[1] == pytest.approx(-f["AH"]) and z == pytest.approx(
        [0, -1, 0], abs=1e-6
    )
    assert not errors(asm.check())


def test_mounting_mismatch_refused():
    c = ISO15552Cylinder(bore=32, stroke=50)
    asm = Assembly()
    asm.ground(c)
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            FlangeMounting(40).interface("cylinder"), c.interface("front_mount")
        )


@pytest.mark.parametrize("thread", sorted(ISO8140))
def test_rod_clevis_iso8140(thread):
    m = ISO8140[thread]
    c = RodClevis(thread)
    lo, hi = bbox_of(c)
    assert hi[2] == pytest.approx(m["CE"] + m["CL"] / 2) and hi[0] - lo[
        0
    ] == pytest.approx(m["CL"])
    assert m["CL"] / 2 <= m["ER"]
    asm = Assembly()
    asm.ground(c)
    pos, _ = world(asm, c, "pivot")
    assert pos[2] == pytest.approx(m["CE"])
    assert c.threads[0].length == pytest.approx(min(m["AV"], m["CE"] - m["LE"]))


@pytest.mark.parametrize("thread", ["M10x1.25", "M16x1.5", "M27x2"])
def test_rod_eye_iso8139(thread):
    m = ISO8139[thread]
    e = RodEye(thread)
    lo, hi = bbox_of(e)
    assert hi[2] == pytest.approx(m["CE"] + m["ER"])
    assert e.threads[0].length == m["AX"]
    assert pn.SphericalBushing(thread).bore_d == m["CN"]


def test_rod_clevis_pin_and_cylinder_chain():
    asm = Assembly()
    c = ISO15552Cylinder(bore=40, stroke=80)
    asm.ground(c)
    clevis = RodClevis("M12x1.25")
    asm.connect(clevis.interface("rod"), c.interface("rod_end"))
    pin = ClevisPin(d=12, grip=24)
    asm.connect(pin.interface("shoulder"), clevis.interface("pivot"))
    pos, _ = world(asm, clevis, "pivot")
    assert pos[2] == pytest.approx(
        ISO15552[40]["L8"] + 80 + ISO15552[40]["WH"] + ISO8140["M12x1.25"]["CE"]
    )
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(RodClevis("M10x1.25").interface("rod"), c.interface("rod_end"))


# --------------------------------------------------------------------------- #
# Threads
# --------------------------------------------------------------------------- #


def test_thread_diameters():
    g = thread_spec("G1/8")
    assert (g.major, g.pitch) == (9.728, pytest.approx(0.9071, abs=1e-4))
    assert g.minor_internal == pytest.approx(8.566, abs=2e-3)  # ISO 228-1 D1
    g2 = thread_spec("G1/2")
    assert g2.minor_internal == pytest.approx(18.631, abs=2e-3)
    m = thread_spec("M10x1.25")
    assert m.minor_external == pytest.approx(
        8.466, abs=1e-3
    ) and m.minor_internal == pytest.approx(8.647, abs=1e-3)
    n = thread_spec("1/4 NPT")
    assert n.pitch == pytest.approx(25.4 / 18, abs=1e-3) and n.tapered
    assert n.major == pytest.approx(
        (0.54 - (0.05 * 0.54 + 1.1) / 18) * 25.4 + 0.8 * 25.4 / 18, abs=1e-3
    )
    with pytest.raises(UnknownSize):
        thread_spec("G7/8")


def test_thread_pairs():
    assert check_thread_pair("G1/4", "G1/4") is None
    assert "taper" in check_thread_pair("R1/8", "G1/8")
    with pytest.raises(ThreadMismatch):
        check_thread_pair("G1/8", "G1/4")
    with pytest.raises(ThreadMismatch):
        check_thread_pair("1/4 NPT", "G1/4")


def test_fitting_on_port_warns_for_taper_in_parallel():
    c = ISO15552Cylinder(bore=32, stroke=50)
    asm = Assembly()
    asm.ground(c)
    asm.connect(
        PushInFitting("straight", 6, "R1/8").interface("thread"),
        c.interface("port_front"),
    )
    asm.connect(
        PushInFitting("straight", 6, "G1/8").interface("thread"),
        c.interface("port_rear"),
    )
    codes = [i["code"] for i in asm.check()]
    assert codes.count("thread_form") == 1
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            PushInFitting("straight", 6, "G1/4").interface("thread"),
            c.interface("port_rear"),
        )


# --------------------------------------------------------------------------- #
# Fittings and tubing
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("key", sorted(KQ2H))
def test_kq2h_dimensions(key):
    m = KQ2H[key]
    b = PushInFittingBody("straight", key[0], "R" + key[1])
    lo, hi = bbox_of(b)
    assert lo[2] == pytest.approx(-(m["L"] - m["A"]))  # engaged thread
    assert hi[0] - lo[0] == pytest.approx(m["H"] / math.cos(math.radians(30)), rel=1e-6)
    asm = Assembly()
    asm.ground(b)
    pos, z = world(asm, b, "tube")
    assert pos[2] == pytest.approx(m["A"]) and z == pytest.approx([0, 0, 1], abs=1e-6)
    assert b.threads[0].designation == "R" + key[1]


@pytest.mark.parametrize("key", sorted(KQ2L))
def test_kq2l_dimensions(key):
    m = KQ2L[key]
    b = PushInFittingBody("elbow", key[0], "R" + key[1])
    asm = Assembly()
    asm.ground(b)
    pos, z = world(asm, b, "tube")
    assert pos == pytest.approx(
        [m["L1"], 0, m["A"] - m["D1"] / 2], abs=1e-6
    ) and z == pytest.approx([1, 0, 0], abs=1e-6)
    lo, hi = bbox_of(b)
    assert hi[2] == pytest.approx(m["A"]) and lo[2] == pytest.approx(
        -(m["L2"] - (m["A"] - m["D1"] / 2))
    )
    # the elbow's engaged thread equals the straight connector's for the same thread
    if key in KQ2H:
        assert m["L2"] - (m["A"] - m["D1"] / 2) == pytest.approx(
            KQ2H[key]["L"] - KQ2H[key]["A"], abs=0.11
        )


@pytest.mark.parametrize("kind", ["straight", "elbow", "tee", "bulkhead"])
@pytest.mark.parametrize("od", [4, 6, 8, 10, 12])
def test_tube_seats_at_insertion_depth_and_od_is_checked(kind, od):
    thread = {4: "R1/8", 6: "G1/8", 8: "G1/4", 10: "1/4 NPT", 12: "R3/8"}[od]
    f = PushInFitting(kind=kind, tube_od=od, thread=thread)
    asm = Assembly()
    asm.ground(f)
    tube = PneumaticTube(od=od, length=100)
    asm.connect(tube.interface("end_a"), f.interface("tube"))
    port_pos, port_z = world(asm, f.body, "tube")
    end_pos, _ = world(asm, tube, "end_a")
    M = [p for p in f.body.ports if p[0] == "collet"][0][1]
    inside = [e - p for e, p in zip(end_pos, port_pos)]
    assert inside == pytest.approx([-M * v for v in port_z], abs=1e-6)
    assert not errors(asm.check())
    other = 6 if od != 6 else 8
    with pytest.raises(IncompatibleInterfaces, match="TubeSizeMismatch"):
        asm.connect(
            PneumaticTube(od=other, length=50).interface("end_a"), f.interface("tube")
        )


def test_tee_and_bulkhead_ports():
    tee = PushInFitting("tee", 8)
    assert {i.anchor.name.value for i in tee.interfaces} >= {"tube", "tube_1", "tube_2"}
    bh = PushInFitting("bulkhead", 6, panel_thickness=4)
    assert bh.nut is not None and bh.panel_hole == 15
    with pytest.raises(ValueError, match="panel thickness"):
        PushInFitting("bulkhead", 6, panel_thickness=12)
    with pytest.raises(UnknownSize):
        PushInFitting("straight", 5)


def test_tube_data_and_bend_check():
    t = PneumaticTube(od=8, material="PA", length=1000)
    assert (t.id, t.min_bend_radius) == (TUBING[("PA", 8)]["ID"], 48)
    assert t.volume_mm3 == pytest.approx(math.pi / 4 * (8**2 - 6**2) * 1000)
    assert t.__bom__()["quantity"] == 1.0 and t.__bom__()["unit"] == "m"
    assert errors(TubeBend(od=8, material="PA", radius=30).check())
    assert not errors(TubeBend(od=8, material="PU", radius=30).check())
    with pytest.raises(TubeSizeMismatch):
        PneumaticTube.for_port(6, 8)


def test_silencer_and_flow_control():
    s = Silencer("G1/4")
    assert s.threads[0].designation == "G1/4"
    fc = pn.FlowControlValve(tube_od=6, thread="R1/8")
    asm = Assembly()
    asm.ground(fc)
    asm.connect(PneumaticTube(6, length=50).interface("end_a"), fc.interface("tube"))
    assert not errors(asm.check())


# --------------------------------------------------------------------------- #
# Valves, FRL
# --------------------------------------------------------------------------- #


def test_valve_on_sub_base_and_manifold():
    v = ValveOnSubBase(size=2, function="5/3 closed centre")
    names = {i.anchor.name.value for i in v.interfaces}
    assert {"port_1", "port_2", "port_3", "port_4", "port_5"} <= names
    assert all(
        i.anchor.name.value != "port_1" or "G3/8" in i.params.value
        for i in v.interfaces
    )
    env = SolenoidValveEnvelope(1, "5/2 double solenoid")
    assert env.operators == 2 and "Envelope" in type(env).__name__
    lo, hi = bbox_of(env)
    assert hi[1] - lo[1] == pytest.approx(43 - 1)  # ISO 5599-1 size 1 station pitch Y
    m = ValveManifold(size=1, stations=3)
    seats = [i for i in m.interfaces if i.type.value == "ValveSeat"]
    assert len(seats) == 3
    asm = Assembly()
    asm.ground(m)
    p0, _ = world(asm, m, "seat0")
    p2, _ = world(asm, m, "seat2")
    assert p2[0] - p0[0] == pytest.approx(2 * 43)
    with pytest.raises(UnknownSize):
        SolenoidValveEnvelope(4)


def test_frl_unit():
    u = FRLUnit("AC30", port="3/8", thread_type="G")
    asm = Assembly()
    asm.ground(u)
    a, _ = world(asm, u.modules[0], "port_in")
    b, _ = world(asm, u.modules[-1], "port_out")
    assert b[0] - a[0] == pytest.approx(
        167
    )  # SMC AC30 overall length A (3 F + 2 joints)
    assert u.part_number == "AC30-F03" and u.__bom__()["mass_kg"] == 1.00
    with pytest.raises(UnknownSize):
        FRLUnit("AC20", port="1/2")


# --------------------------------------------------------------------------- #
# Calculators
# --------------------------------------------------------------------------- #


def test_calculators():
    f = cylinder_force(32, 12, 6)
    assert f["extend_n"] == pytest.approx(0.6 * math.pi / 4 * 32**2)
    assert f["retract_n"] == pytest.approx(0.6 * math.pi / 4 * (32**2 - 12**2))
    a = air_consumption(32, 12, 100, 6, cycles_per_min=10)
    swept = math.pi / 4 * (2 * 32**2 - 12**2) * 100
    assert a["nl_per_cycle"] == pytest.approx(swept * (7.013 / 1.013) * 1e-6)
    assert a["nl_per_min"] == pytest.approx(10 * a["nl_per_cycle"])
    s = pn.max_stroke_for_load(12, 25, 1000, "pinned-pinned", 3.5)
    assert buckling_check(12, s + 25, 1000, "pinned-pinned", 3.5)[
        "utilisation"
    ] == pytest.approx(1.0, rel=1e-6)
    with pytest.raises(UnknownSize):
        buckling_check(12, 100, 10, "glued")


# --------------------------------------------------------------------------- #
# Vendors
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "pn_,item,inputs",
    [
        ("DSBC-32-100-PPVA-N3", "ISO15552Cylinder", {"bore": 32, "stroke": 100}),
        ("DSNU-25-80-PPV-A", "RoundCylinder", {"bore": 25, "stroke": 80}),
        (
            "ADN-50-40-A-P-A",
            "CompactCylinder",
            {"bore": 50, "stroke": 40, "rod_end": "male"},
        ),
        (
            "QS-G1/4-8",
            "PushInFitting",
            {"kind": "straight", "tube_od": 8, "thread": "G1/4"},
        ),
        (
            "QSL-1/8-6",
            "PushInFitting",
            {"kind": "elbow", "tube_od": 6, "thread": "R1/8"},
        ),
        ("QST-10", "PushInFitting", {"kind": "tee", "tube_od": 10}),
        ("C96SDB63-250C", "ISO15552Cylinder", {"bore": 63, "stroke": 250}),
        (
            "KQ2L06-01AS",
            "PushInFitting",
            {"kind": "elbow", "tube_od": 6, "thread": "R1/8"},
        ),
        (
            "KQ2H12-N04A",
            "PushInFitting",
            {"kind": "straight", "tube_od": 12, "thread": "1/2 NPT"},
        ),
        ("KQ2E06-00A", "PushInFitting", {"kind": "bulkhead", "tube_od": 6}),
    ],
)
def test_part_number_grammar(pn_, item, inputs):
    cfg = parse_part_number(pn_)
    assert cfg["item"] == item and cfg["inputs"] == inputs
    obj = from_part_number(pn_)
    assert obj.part_number == pn_
    assert obj.__bom__()["part_number"] == pn_


def test_part_number_errors():
    for bad in (
        "DSBC-32-100",
        "DSBC-32-100-XYZ",
        "KQ2H06-00A",
        "KQ2T06-01A",
        "QST-G1/8-6",
        "FOO-1",
        "KQ2H06-M5A",
    ):
        with pytest.raises(PartNumberError):
            parse_part_number(bad)
    assert parse_part_number("C96SDB32-100C")["mounting"] == "basic"


# --------------------------------------------------------------------------- #
# Demo
# --------------------------------------------------------------------------- #


def test_pick_and_place_demo():
    p = PickAndPlaceAxis(x_position=120, z_position=30, payload_kg=1.0)
    issues = p.check()
    assert not errors(issues), errors(issues)
    assert {"pneumatics.payload", "pneumatics.tube_runs", "pneumatics.buckling"} <= {
        i["code"] for i in issues
    }
    rod, _ = world(p, p.x_cylinder.piston_rod, "rod_end")
    assert rod[0] == pytest.approx(
        20 + HNC[32]["AU"] + ISO15552[32]["L8"] + 200 + ISO15552[32]["WH"] + 120
    )
    assert rod[2] == pytest.approx(
        HNC[32]["AH"]
    )  # cylinder axis at the foot's axis height
    seat, z = world(p, p.carriage, "cylinder_seat")
    assert z == pytest.approx([0, 0, 1], abs=1e-6)
    zrod, zdir = world(p, p.z_cylinder.piston_rod, "rod_end")
    assert zdir == pytest.approx([0, 0, -1], abs=1e-6)
    assert show_dag(p)["checks"]
    heavy = PickAndPlaceAxis(payload_kg=8)
    assert [i["code"] for i in errors(heavy.check())] == ["pneumatics.payload"]


def test_bom_contract():
    c = ISO15552Cylinder(bore=32, stroke=100)
    assert c.barrel.__bom__()["mass_kg"] > 0
    f = PushInFitting("elbow", 8, "G1/4")
    b = f.__bom__()
    assert (
        b["part_number"] == "KQ2L08-G02A"
        and b["explode"] is False
        and b["vendors"][0]["vendor"] == "SMC"
    )
    assert FootMounting(32).__bom__()["part_number"] == "HNC-32"
    assert DENSITY["aluminium"] == 2.70
