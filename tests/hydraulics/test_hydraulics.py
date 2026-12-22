"""cadbuildr-hydraulics: dimensions against the cited standards, analytic
volumes (cross-checked with the OCC kernel when the parts were written),
interfaces and mate rules, checks, manifest and the power-unit demo."""

from __future__ import annotations

import math

import pytest

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.interfaces import IncompatibleInterfaces
from cadbuildr.foundation.library import evaluate, get_manifest

import cadbuildr.robotics.hydraulics as hy
from cadbuildr.robotics.hydraulics import (
    BellHousing,
    BentTube,
    CuttingRing,
    ElectricMotorEnvelope,
    GearPumpEnvelope,
    HoseAssembly,
    HydraulicPowerUnit,
    HydraulicTube,
    ISO6020Cylinder,
    ISO6022CylinderEnvelope,
    ManifoldBlock,
    ORing,
    PortBlock,
    PortMismatch,
    RoutingError,
    SolenoidValveEnvelope,
    StrokeError,
    Subplate,
    TubeFitting,
    TubeFittingBody,
    TubeNut,
    UnknownSize,
    buckling_check,
    check_thread_pair,
    cylinder_force,
    end_dims,
    flow_velocity,
    port_spec,
    stud_for,
    thread_spec,
    tube_rating,
    world_pose,
)
from cadbuildr.robotics.hydraulics.tables import (
    HOSES,
    IEC_FLANGE,
    ISO_1179,
    ISO_4401,
    ISO_6020_2,
    ISO_6149,
    ISO_8434_1,
    SAE_J1926,
    SAE_J744,
)

pytestmark = pytest.mark.filterwarnings("ignore")
IN = 25.4


def errors(issues):
    return [i for i in issues if i["severity"] == "error"]


def close(a, b, tol=1e-6):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


# --------------------------------------------------------------------------- #
# Manifest / registry
# --------------------------------------------------------------------------- #


def test_manifest_lists_every_item_and_toolbar_covers_them():
    m = get_manifest("cadbuildr.robotics.hydraulics")
    assert "errors" not in m or not m["errors"], m.get("errors")
    ids = {i["id"] for i in m["items"]}
    listed = {i for s in m["toolbar"]["sections"] for i in s["items"]}
    assert ids == listed
    assert m["toolbar"]["tab"] == "Hydraulics"
    assert len(ids) == 36


def _configs():
    m = get_manifest("cadbuildr.robotics.hydraulics")
    return [
        (i["id"], c["name"], c["values"])
        for i in m["items"]
        for c in i.get("configurations") or []
    ]


@pytest.mark.parametrize(
    "item,name,inputs", _configs(), ids=lambda v: str(v) if isinstance(v, str) else None
)
def test_every_configuration_builds(item, name, inputs):
    res = evaluate({"item": item, "inputs": inputs})
    assert res["ok"], res.get("error")


def test_evaluate_finds_items_by_library_id():
    res = evaluate(
        {
            "item": "robotics.hydraulics:ISO6020Cylinder",
            "inputs": {"bore": 63, "stroke": 150},
        }
    )
    assert res["ok"], res.get("error")


# --------------------------------------------------------------------------- #
# Threads
# --------------------------------------------------------------------------- #


def test_unified_metric_bsp_nptf_threads():
    t = thread_spec("3/4-16 UN")
    P = IN / 16
    assert t.major == pytest.approx(19.05) and t.pitch == pytest.approx(P, abs=1e-4)
    assert t.minor_internal == pytest.approx(19.05 - 1.082532 * P, abs=1e-3)
    assert thread_spec("1-5/16-12").major == pytest.approx(1.3125 * IN, abs=1e-3)
    m = thread_spec("M18x1.5")
    assert m.minor_internal == pytest.approx(18 - 1.08253 * 1.5, abs=1e-3)
    assert thread_spec("G1/4").major == pytest.approx(13.157)
    n = thread_spec("1/4 NPTF")  # E0 = D - (0.05 D + 1.1) p, D = 0.540 in, p = 1/18
    e0 = (0.540 - (0.05 * 0.540 + 1.1) / 18) * IN
    assert n.major == pytest.approx(e0 + 0.8 * IN / 18, abs=1e-3)
    check_thread_pair("M14x1.5", "M14x1.5")
    with pytest.raises(PortMismatch):
        check_thread_pair("9/16-18 UN", "3/4-16 UN")
    with pytest.raises(UnknownSize):
        thread_spec("Q3")


# --------------------------------------------------------------------------- #
# Ports
# --------------------------------------------------------------------------- #


def test_port_tables_match_the_standards():
    # SAE J1926 -8 (Parker ORD 5700 Table 4-5): 3/4-16, F 1.188, D .811 x E .100, 908 ring
    d = SAE_J1926[8]
    assert d["thread"] == "3/4-16 UN" and d["oring"] == "AS568-908"
    assert d["spot_face"] == pytest.approx(1.188 * IN, abs=1e-3)
    assert (
        d["counterbore_d"] == pytest.approx(0.811 * IN, abs=1e-3)
        and d["cone_angle"] == 15
    )
    # ISO 6149-1 Table 1, M18x1.5: d2 30, d5 19.8, L1 2.4, L4 14.5, Z 15
    i = ISO_6149["M18x1.5"]
    assert (
        i["spot_face"],
        i["counterbore_d"],
        i["counterbore_depth"],
        i["thread_depth"],
        i["cone_angle"],
    ) == (30, 19.8, 2.4, 14.5, 15)
    # ISO 1179-1 Table 1, G1/2: d3 21, d4 W 29.6, L2 15, L3 19
    g = ISO_1179["1/2"]
    assert (
        g["counterbore_d"],
        g["spot_face"],
        g["thread_depth"],
        g["drill_depth"],
    ) == (21, 29.6, 15, 19)
    with pytest.raises(UnknownSize):
        port_spec("ORB", -7)
    with pytest.raises(UnknownSize):
        port_spec("ISO6149", "M19x1.5")


@pytest.mark.parametrize(
    "pt,size,vol",
    [
        ("ORB", "-8", 56493.8),
        ("ISO6149", "M18x1.5", 56423.8),
        ("BSPP", "1/2", 61341.6),
        ("NPTF", "1/4", 25499.4),
    ],
)
def test_port_block_volume_matches_kernel(pt, size, vol):
    """Analytic volume of the block with its port = the OCC kernel volume."""
    b = PortBlock(pt, size)
    assert b.volume_mm3 == pytest.approx(vol, rel=2e-4)
    spec = b.spec
    assert b.width == pytest.approx(
        round(max(spec.spot_face_d, spec.major * 1.5) + 12, 1)
    )
    # the port anchor sits on the spot face
    pos, z = world_pose(b, b, "port")
    assert z == pytest.approx((0, 0, 1)) and pos[2] == pytest.approx(
        b.height - spec.spot_face_depth
    )
    assert b.threads[0].designation == spec.thread and b.threads[0].kind == "internal"


def test_port_profile_counterbore_reaches_the_thread():
    # ISO 6149: the 15 deg cone from d5 over L1 stays above the thread major
    for key in ISO_6149:
        s = port_spec("ISO6149", key)
        bottom = s.counterbore_d - 2 * s.counterbore_depth * math.tan(
            math.radians(s.counterbore_angle)
        )
        assert bottom > s.major - 0.01, key
    for dash in SAE_J1926:
        s = port_spec("ORB", dash)
        bottom = s.counterbore_d - 2 * s.counterbore_depth * math.tan(
            math.radians(s.counterbore_angle)
        )
        assert bottom > s.major - 0.01, dash


def test_oring_torus_volume():
    o = ORing("AS568-908")
    assert o.id == pytest.approx(0.644 * IN, abs=1e-3) and o.cs == pytest.approx(
        0.087 * IN, abs=1e-3
    )
    R, r = o.id / 2 + o.cs / 2, o.cs / 2
    assert o.volume_mm3 == pytest.approx(2 * math.pi**2 * R * r * r)
    assert ORing("15.3x2.2").id == 15.3
    with pytest.raises(UnknownSize):
        ORing("AS568-999")


# --------------------------------------------------------------------------- #
# Tube fittings
# --------------------------------------------------------------------------- #


def test_iso8434_table_and_ends():
    assert ISO_8434_1["L12"] == (12, "M18x1.5", 250, "M16x1.5")
    assert ISO_8434_1["S16"] == (16, "M24x1.5", 400, "M22x1.5")
    e = end_dims("24DEG", "L12")
    assert e.extra["mouth_r"] == pytest.approx(
        6 + e.extra["cone"] * math.tan(math.radians(12)), abs=1e-3
    )
    assert stud_for("24DEG", "L12", "ISO6149") == "M16x1.5"
    assert stud_for("24DEG", "L10", "BSPP") == "1/4"
    assert end_dims("ORFS", "-8").thread == "13/16-16 UN"
    assert end_dims("JIC", -8).thread == "3/4-16 UN"
    with pytest.raises(UnknownSize):
        end_dims("24DEG", "L13")


@pytest.mark.parametrize(
    "args,vol",
    [
        (("24DEG", "L12", "straight"), 9812.8),
        (("24DEG", "L12", "stud"), 8646.6),
        (("24DEG", "S16", "elbow"), 35873.1),
        (("24DEG", "L15", "tee"), 29906.7),
        (("ORFS", "-8", "stud", "ORB"), 13352.2),
        (("JIC", "-8", "elbow"), 17849.9),
        (("JIC", "-6", "stud", "NPTF"), 5352.6),
        (("24DEG", "L12", "bulkhead"), 15308.8),
    ],
)
def test_fitting_body_volume_matches_kernel(args, vol):
    b = TubeFittingBody(*args)
    assert b.volume_mm3 == pytest.approx(vol, rel=2e-4)


def test_fitting_body_ends_and_rating():
    b = TubeFittingBody("24DEG", "L12", "stud", "ISO6149")
    e = b.end
    pos, z = world_pose(b, b, "a")
    assert z == pytest.approx((0, 0, 1)) and pos[2] == pytest.approx(b.half + e.length)
    assert b.interface("a").spec.params["gender"] == "male"
    assert b.interface("stud_face").spec.params["thread"] == "M16x1.5"
    assert b.pressure_bar == 250  # min(ISO 8434-1 L12 250, ISO 6149 stud 630)
    el = TubeFittingBody("24DEG", "S16", "elbow")
    pa, za = world_pose(el, el, "a")
    pb, zb = world_pose(el, el, "b")
    assert za == pytest.approx((0, 0, 1)) and zb == pytest.approx((1, 0, 0))
    assert pa[2] == pytest.approx(pb[0])


def test_made_up_fitting_places_nut_ring_and_seal_on_each_end():
    f = TubeFitting("24DEG", "L12", "tee")
    assert not errors(f.check())
    for end, nut in f.nuts.items():
        pn, zn = world_pose(f, nut, "body")
        pr, zr = world_pose(f, f.seals[end], "seat")
        pe, ze = world_pose(f, f.body, end)
        assert close(pn, pe) and close(pr, pe)
        assert zn == pytest.approx(tuple(-c for c in ze))
    o = TubeFitting("ORFS", "-8", "stud", "ORB")
    assert not errors(o.check())
    assert set(o.seals) == {"a"} and o.body.stud_spec.oring[0] == "AS568-908"


def test_fitting_mismatches_refused():
    asm = Assembly()
    body = TubeFittingBody("24DEG", "L12")
    asm.ground(body)
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(TubeNut("24DEG", "L15").interface("body"), body.interface("a"))
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(TubeNut("JIC", "-8").interface("body"), body.interface("b"))
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            HydraulicTube(10, 1.5, 100).interface("a"), body.interface("a_tube")
        )


def test_stud_in_wrong_port_refused():
    asm = Assembly()
    blk = PortBlock("ISO6149", "M16x1.5")
    asm.ground(blk)
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            TubeFitting("24DEG", "L12", "stud", "ORB").interface("stud"),
            blk.interface("port"),
        )
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            TubeFitting("24DEG", "L10", "stud", "ISO6149").interface("stud"),
            blk.interface("port"),
        )
    ok = TubeFitting("24DEG", "L12", "stud", "ISO6149")
    asm.connect(ok.interface("stud"), blk.interface("port"))
    assert not errors(asm.check())


def test_nut_and_ring_volumes_match_kernel():
    assert TubeNut("24DEG", "L12").volume_mm3 == pytest.approx(
        6458.0, rel=5e-3
    )  # hex chamfers untracked
    assert CuttingRing("L12").volume_mm3 == pytest.approx(480.3, rel=1e-3)


# --------------------------------------------------------------------------- #
# Tube and hose
# --------------------------------------------------------------------------- #


def test_barlow_rating_din2413():
    # p = 20 (ReH / 1.5) s / OD
    assert tube_rating(12, 1.5, "E235") == pytest.approx(
        20 * 235 / 1.5 * 1.5 / 12, abs=0.05
    )
    assert tube_rating(38, 5, "E355") == pytest.approx(
        20 * 355 / 1.5 * 5 / 38, abs=0.05
    )
    t = HydraulicTube(20, 2.0, 1000)
    assert t.volume_mm3 == pytest.approx(math.pi / 4 * (20**2 - 16**2) * 1000)
    with pytest.raises(UnknownSize):
        HydraulicTube(12, 3.5, 100)


def test_bent_tube_route_length_volume_and_ends():
    t = BentTube(12, 1.5, [(0, 0, 0), (0, 0, 200), (150, 0, 200)])
    R = 30.0
    L = (200 - R) + (150 - R) + math.pi / 2 * R
    assert t.developed_length == pytest.approx(L, abs=0.01)
    assert t.volume_mm3 == pytest.approx(math.pi / 4 * (12**2 - 9**2) * L, rel=1e-9)
    pa, za = world_pose(t, t, "a")
    pb, zb = world_pose(t, t, "b")
    assert close(pa, (0, 0, 0)) and za == pytest.approx((0, 0, -1))
    assert close(pb, (150, 0, 200), 1e-6) and zb == pytest.approx((1, 0, 0))
    with pytest.raises(RoutingError):
        BentTube(12, 1.5, [(0, 0, 0), (0, 0, 20), (150, 0, 20)])


def test_bent_tube_checks():
    tight = BentTube(12, 1.5, [(0, 0, 0), (0, 0, 200), (150, 0, 200)], bend_radius=15,
                     system_pressure_bar=350, safety=1.25, flow_lpm=30, line="pressure")  # fmt: skip
    codes = {i["code"]: i["severity"] for i in tight.__checks__()}
    assert codes["hydraulics.bend_radius"] == "error"
    assert codes["hydraulics.pressure_rating"] == "error"  # 391.7 < 437.5
    assert codes["hydraulics.velocity"] == "warning"  # 30 l/min in ID 9: 7.9 m/s
    assert flow_velocity(30, 9) == pytest.approx(
        30 / 60000 / (math.pi * 0.009**2 / 4)
    )


def test_hose_table_and_assembly_checks():
    assert HOSES["2SN"][8] == (12.7, 22.2, 275, 180)
    assert HOSES["R12"][12][2] == 276
    h = HoseAssembly("2SN", 8, "24DEG", "L12", [(0, 0, 0), (0, 0, 250), (400, 0, 250), (400, 0, 0)], 180,
                     system_pressure_bar=200, flow_lpm=40)  # fmt: skip
    c = {i["code"]: i for i in h.__checks__()}
    assert c["hydraulics.bend_radius"]["severity"] == "info"
    assert (
        c["hydraulics.pressure_rating"]["severity"] == "info"
    )  # min(275, L12 250) >= 200
    assert c["hydraulics.velocity"]["severity"] == "warning"  # 5.3 m/s
    pa, za = world_pose(h, h.fitting_a.stem, "body")
    assert za == pytest.approx((0, 0, -1)) and pa[2] < 0
    bad = HoseAssembly(
        "2SC", 6, "24DEG", "L10", [(0, 0, 0), (0, 0, 200), (150, 0, 200)], 40
    )
    assert errors(bad.__checks__())[0]["code"] == "hydraulics.bend_radius"
    with pytest.raises(UnknownSize):
        HoseAssembly("R12", 4)


# --------------------------------------------------------------------------- #
# Cylinders
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("bore", sorted(ISO_6020_2))
def test_iso6020_layout_against_table(bore):
    d = ISO_6020_2[bore]
    s = 150
    c = ISO6020Cylinder(bore=bore, stroke=s, mounting="MP1", pressure_bar=100)
    pos, z = world_pose(c, c.piston_rod, "rod_end")
    assert z == pytest.approx((0, 0, 1)) and pos[2] == pytest.approx(d["ZJ"] + s)
    ph, _ = world_pose(c, c.head, "port")
    pc, _ = world_pose(c, c.cap, "port")
    assert ph[2] == pytest.approx(d["ZJ"] + s - d["Y"])  # Y: shoulder to head port
    assert ph[2] - pc[2] == pytest.approx(d["PJ"] + s)  # PJ + stroke between ports
    assert c.cap.interface("port").spec.params["thread"] == f"G{d['EE']}"
    pin, _ = world_pose(c, c.cap, "pin")
    assert pin[2] == pytest.approx(-d["L"]) and d["ZJ"] + d["L"] + s == pytest.approx(
        pos[2] - pin[2]
    )
    assert c.layout["tube0"] > 0 and c.layout["piston"] > 0


def test_iso6020_extension_mounts_and_forces():
    c = ISO6020Cylinder(
        bore=50,
        rod=28,
        stroke=200,
        stroke_position=200,
        mounting="ME5",
        pressure_bar=160,
    )
    pos, _ = world_pose(c, c.piston_rod, "rod_end")
    assert pos[2] == pytest.approx(159 + 400)
    m, zm = world_pose(c, c.flange, "mount")
    assert m[2] == pytest.approx(159 + 200 - 41) and zm == pytest.approx((0, 0, 1))
    f = cylinder_force(50, 28, 160)
    assert c.forces == f
    assert f["push_n"] == pytest.approx(16 * math.pi * 50**2 / 4, rel=1e-6)
    assert f["pull_n"] == pytest.approx(
        16 * math.pi * (50**2 - 28**2) / 4, rel=1e-6
    )
    ms2 = ISO6020Cylinder(bore=100, rod=56, stroke=100, mounting="MS2")
    mp, zp = world_pose(ms2, ms2.cap, "mount")
    assert zp == pytest.approx((0, -1, 0)) and mp[1] == pytest.approx(
        -ISO_6020_2[100]["E"] / 2
    )
    with pytest.raises(StrokeError):
        ISO6020Cylinder(bore=50, stroke=100, stroke_position=150)
    with pytest.raises(UnknownSize):
        ISO6020Cylinder(bore=55)
    with pytest.raises(UnknownSize):
        ISO6020Cylinder(bore=50, rod=40)


def test_cylinder_checks_buckling_and_series_pressure():
    long = ISO6020Cylinder(
        bore=40, rod=18, stroke=800, mounting="ME5", rod_end="free", pressure_bar=160
    )
    e = errors(long.check())
    assert any(i["code"] == "hydraulics.buckling" for i in e)
    assert any(i["code"] == "hydraulics.buckling" for i in show_dag(long)["checks"])
    over = ISO6020Cylinder(bore=63, stroke=100, pressure_bar=200)
    assert any(
        i["code"] == "hydraulics.cylinder_pressure" for i in errors(over.check())
    )
    # Euler: F = pi^2 E I / (K L)^2, rod 18, L 1000, K 2 (slenderness 444 > 90)
    r = buckling_check(18, 1000, 1000, "fixed-free", 1.0)
    I = math.pi * 18**4 / 64
    assert r["method"] == "Euler" and r["buckling_n"] == pytest.approx(
        math.pi**2 * 2.1e5 * I / 2000**2, abs=0.1
    )
    t = buckling_check(56, 300, 1000, "pinned-pinned", 1.0)  # slenderness 21: Tetmajer
    assert t["method"] == "Tetmajer" and t["buckling_n"] == pytest.approx(
        math.pi * 56**2 / 4 * (335 - 0.62 * 1200 / 56), abs=0.1
    )


def test_iso6022_envelope():
    c = ISO6022CylinderEnvelope(bore=100, rod=70, stroke=300, stroke_position=100)
    pos, _ = world_pose(c, c.piston_rod, "rod_end")
    assert pos[2] == pytest.approx(335 + 300 + 100)
    assert c.piston_rod.thread == "M48x2"
    assert c.body.interface("port_cap").spec.params["port_type"] == "ISO6149"
    assert not any(
        i["code"] == "hydraulics.cylinder_pressure" for i in errors(c.check())
    )


# --------------------------------------------------------------------------- #
# ISO 4401
# --------------------------------------------------------------------------- #


def test_iso4401_patterns():
    p = ISO_4401["03"]["ports"]
    assert p["P"][:2] == (21.5, 25.9) and p["T"][:2] == (21.5, 5.1)
    assert p["A"][:2] == (12.7, 15.5) and p["B"][:2] == (30.2, 15.5)
    assert [b[1:3] for b in ISO_4401["03"]["bolts"]] == [
        (0, 0),
        (40.5, -0.75),
        (40.5, 31.75),
        (0, 31),
    ]
    assert ISO_4401["05"]["ports"]["T1"][:2] == (50.8, 32.5)
    assert [b[1:3] for b in ISO_4401["07"]["bolts"]][:4] == [
        (0, 0),
        (101.6, 0),
        (101.6, 69.9),
        (0, 69.9),
    ]
    assert [b[1:3] for b in ISO_4401["08"]["bolts"]][:4] == [
        (0, 0),
        (130.2, 0),
        (130.2, 92.1),
        (0, 92.1),
    ]


def test_valve_on_manifold_aligns_bolt_holes():
    asm = Assembly()
    man = ManifoldBlock("03", 3, "ISO6149")
    asm.ground(man)
    v = SolenoidValveEnvelope("03", 2)
    asm.connect(v.interface("face"), man.interface("seat_2"))
    seat, zs = world_pose(asm, man, "seat_2")
    face, zf = world_pose(asm, v, "face")
    assert close(seat, face) and zf == pytest.approx(tuple(-c for c in zs))
    assert seat[0] == pytest.approx(
        1.5 * man.pitch - 20.25
    )  # pattern centre over the station
    assert (
        man.length == pytest.approx(3 * man.pitch)
        and man.pitch >= ISO_4401["03"]["face"][0]
    )
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            SolenoidValveEnvelope("05").interface("face"), man.interface("seat_1")
        )
    ports = {n for n in man.ports}
    assert {"port_P", "port_T", "port_A1", "port_B3"} <= ports
    assert not errors(asm.check())


def test_subplate_galleries_and_threads():
    s = Subplate("05", "BSPP")
    assert set(s.side_ports) == {"A", "B", "P", "T"}
    bolts = [t for t in s.threads if t.anchor.startswith("seat_F")]
    assert len(bolts) == 4 and bolts[0].designation == "M6x1"


# --------------------------------------------------------------------------- #
# Power unit
# --------------------------------------------------------------------------- #


def test_sae_j744_and_iec_flanges():
    assert SAE_J744["A"][:4] == (82.55, 6.35, 106.4, 11.1)
    assert SAE_J744["B"][:4] == (101.6, 9.65, 146.0, 14.3)
    assert IEC_FLANGE[90][:4] == ("FF165", 200, 165, 130)
    p = GearPumpEnvelope("A", 8, rpm=1500)
    assert p.flow_lpm == pytest.approx(8 * 1500 * 0.92 / 1000, abs=0.01)
    asm = Assembly()
    bell = BellHousing(90, "A")
    asm.ground(bell)
    motor = ElectricMotorEnvelope(90)
    asm.connect(motor.interface("flange"), bell.interface("motor"))
    asm.connect(p.interface("flange"), bell.interface("pump"))
    ms, _ = world_pose(asm, motor, "shaft")
    ps, _ = world_pose(asm, p, "shaft")
    assert ps[2] - ms[2] == pytest.approx(12.0)  # coupling gap
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            GearPumpEnvelope("B", 25).interface("flange"), bell.interface("pump")
        )
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            ElectricMotorEnvelope(132).interface("flange"), bell.interface("motor")
        )


# --------------------------------------------------------------------------- #
# Demo
# --------------------------------------------------------------------------- #


def test_power_unit_demo_closes_every_line_and_checks_clean():
    h = HydraulicPowerUnit()
    issues = h.check()
    assert not errors(issues), errors(issues)
    codes = {i["code"] for i in issues}
    assert {
        "hydraulics.pressure_rating",
        "hydraulics.velocity",
        "hydraulics.bend_radius",
        "hydraulics.buckling",
    } <= codes
    ends = {
        "suction": "lid_suction",
        "pressure": "man_P",
        "return": "filter_in",
        "cylinder_cap": "cyl_cap",
    }
    for key, fit in ends.items():
        tube = h.lines[key]
        pb, zb = world_pose(h, tube, "b")
        ps, zs = world_pose(h, h.fittings[fit].body, "a_tube")
        stop = h.fittings[fit].body.end.extra["stop"]
        assert close(pb, tuple(p - z * stop for p, z in zip(ps, zs)), 1e-6), key
        assert zb == pytest.approx(tuple(-c for c in zs), abs=1e-9)
    hose = h.lines["cylinder_head"]
    pe, ze = world_pose(h, hose.fitting_b.stem, "body")
    pf, zf = world_pose(h, h.fittings["cyl_head"].body, "a")
    assert close(pe, pf, 1e-6) and ze == pytest.approx(tuple(-c for c in zf), abs=1e-9)
    assert h.flow_lpm == pytest.approx(5.5 * 1450 * 0.92 / 1000, abs=0.01)
    assert h.lines["suction"].bends == []  # straight down through the lid


def test_power_unit_overpressure_fails_checks():
    h = HydraulicPowerUnit(pressure_bar=250)
    e = errors(h.check())
    assert any(i["code"] == "hydraulics.cylinder_pressure" for i in e)
    assert any(
        i["code"] == "hydraulics.pressure_rating" for i in e
    )  # L10 fittings 250 < 312.5


def test_skill_example_runs():
    """The SKILL.md / docs example."""
    asm = Assembly()
    man = ManifoldBlock("03", stations=2, port_type="BSPP")
    asm.ground(man)
    asm.connect(
        SolenoidValveEnvelope("03", 2).interface("face"), man.interface("seat_1")
    )
    fit = TubeFitting("24DEG", "L10", "stud", "BSPP")
    asm.connect(fit.interface("stud"), man.interface("port_A1"))
    tube = BentTube(
        10,
        1.5,
        [(0, 0, 0), (0, 0, 120), (200, 0, 120)],
        system_pressure_bar=160,
        flow_lpm=8,
        line="pressure",
    )
    asm.connect(tube.interface("a"), fit.interface("a"))
    msgs = [i["message"] for i in asm.check() if i["code"].startswith("hydraulics")]
    assert msgs == [
        "tube 10x1.5 E235 rated 470 bar >= 160 bar",
        "pressure line: 3.46 m/s <= 5 m/s",
    ]
