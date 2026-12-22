"""Dimension tables, each with its source.

All lengths in mm, pressures in bar unless a name says otherwise. Values a
standard does not give (or that came from a vendor catalogue rather than
the standard) are listed under ``ESTIMATED`` next to their table, and the
parts that use them repeat that in their docstrings.

Sources (public previews / datasheets; no vendor drawings redistributed):

* SAE J1926-1 straight-thread O-ring boss ports: Parker O-Ring Handbook
  ORD 5700, *Design Table 4-5: Boss Dimensions for Industrial Straight
  Thread Tube Fitting O-ring Gaskets per SAE J1926* (inch); 900-series
  O-rings (AS568 -9xx) from the same table. SAE J1926-1 = ISO 11926-1.
* ISO 6149-1:2006 Table 1 (port dimensions), iTeh sample
  https://cdn.standards.iteh.ai/samples/39281/ (O-ring sizes: ISO 6149-2
  stud-end O-rings, as listed in vendor catalogues).
* ISO 1179-1:2013 Table 1 (BSPP ports), iTeh sample
  https://cdn.standards.iteh.ai/samples/60250/.
* ASME B1.20.1 / B1.20.3 (NPT / NPTF) via :mod:`.threads`.
* ISO 8434-1:2018 Table 1 (24 degree cone connectors: tube OD -> nut thread,
  working pressure, ISO 6149 stud thread), iTeh sample
  https://cdn.standards.iteh.ai/samples/62079/.
* EN 10305-4 (seamless cold-drawn tubes for hydraulic and pneumatic power
  systems): sizes and the E235 / E355 minimum yield strengths; working
  pressure by the Barlow formula as DIN 2413 (static, case I) uses it:
  ``p = 20 * (Re / S) * s / OD`` bar, ``S = 1.5``.
* SAE J1453 / ISO 8434-3 O-ring face seal (ORFS): thread and AS568 O-ring
  per dash size; SAE J514 37 degree flare (JIC): thread per dash size.
* Hoses: EN 853 (1SN / 2SN), EN 857 (2SC), SAE J517 100R1AT / 100R2AT /
  100R12 (working pressure, minimum bend radius, inside diameter).
* ISO 4401:1994 Tables 2-3 (size 03, iTeh sample
  https://cdn.standards.iteh.ai/samples/10306/), Bucher Hydraulics
  interface sheets 400-P-050101 (size 05) and 400-P-070101 (size 07), and
  the Eaton Vickers KBFDG5V catalogue V-VLDI-MC003-E2 p.13 / Weber-Hydraulik
  port patterns 110410 (size 08).
* ISO 6020-2:2015 Table 1 (rods, KK, A, E, Y, PJ; iTeh sample
  https://cdn.standards.iteh.ai/samples/61339/) and ISO 6020-2:1991
  Tables 1-5 (EE ports, ME5 / ME6 / MP1 / MP3; iTeh sample
  https://cdn.standards.iteh.ai/samples/12223/).
* ISO 6022:2006 Table 1 (mill-type, 250 bar; iTeh sample
  https://cdn.standards.iteh.ai/samples/36109/).
* SAE J744 two-bolt pump mounting flanges 82-2 (A) and 101-2 (B) as
  reprinted in gear-pump datasheets; IEC 60072-1 flange motors (FF165 /
  FF215 / FF265).
* Flow velocity limits: Parker techConnect *Sizing Tube to Maximize System
  Efficiency* (suction 4 ft/s = 1.2 m/s, return 10 ft/s = 3.0 m/s) and the
  ContiTech hose ID nomograph (pressure lines 15 ft/s = 4.6 m/s); the
  pressure-line default of 5 m/s sits between those and Parker's 25 ft/s.
"""

from __future__ import annotations

from typing import Dict, Tuple

INCH = 25.4


def _mm(x: float) -> float:
    return round(x * INCH, 3)


# --------------------------------------------------------------------------- #
# Ports
# --------------------------------------------------------------------------- #

# SAE J1926-1 (Parker ORD 5700 Design Table 4-5), inch:
# dash: (tube OD, thread, O-ring dash, ring W, ring ID, B full thread depth,
#        C passage dia, D counterbore dia, E counterbore depth, F spot face dia,
#        J tap drill depth, K counterbore angle deg, L squareness dia)
_J1926_IN = {
    2: (0.125, "5/16-24", "902", 0.064, 0.239, 0.390, 0.062, 0.358, 0.074, 0.672, 0.468, 12, 0.438),
    3: (0.1875, "3/8-24", "903", 0.064, 0.301, 0.390, 0.125, 0.421, 0.074, 0.750, 0.468, 12, 0.500),
    4: (0.250, "7/16-20", "904", 0.072, 0.351, 0.454, 0.172, 0.487, 0.093, 0.828, 0.547, 12, 0.563),
    5: (0.3125, "1/2-20", "905", 0.072, 0.414, 0.454, 0.234, 0.550, 0.093, 0.960, 0.547, 12, 0.625),
    6: (0.375, "9/16-18", "906", 0.078, 0.468, 0.500, 0.297, 0.616, 0.097, 0.906, 0.609, 12, 0.688),
    8: (0.500, "3/4-16", "908", 0.087, 0.644, 0.562, 0.391, 0.811, 0.100, 1.188, 0.688, 15, 0.875),
    10: (0.625, "7/8-14", "910", 0.097, 0.755, 0.656, 0.484, 0.942, 0.100, 1.344, 0.781, 15, 1.000),
    12: (0.750, "1-1/16-12", "912", 0.116, 0.924, 0.750, 0.609, 1.148, 0.130, 1.625, 0.906, 15, 1.250),
    14: (0.875, "1-3/16-12", "914", 0.116, 1.047, 0.750, 0.719, 1.273, 0.130, 1.765, 0.906, 15, 1.375),
    16: (1.000, "1-5/16-12", "916", 0.116, 1.171, 0.750, 0.844, 1.398, 0.130, 1.910, 0.906, 15, 1.500),
    20: (1.250, "1-5/8-12", "920", 0.118, 1.475, 0.750, 1.078, 1.713, 0.132, 2.270, 0.906, 15, 1.875),
    24: (1.500, "1-7/8-12", "924", 0.118, 1.720, 0.750, 1.312, 1.962, 0.132, 2.560, 0.906, 15, 2.125),
    32: (2.000, "2-1/2-12", "932", 0.118, 2.337, 0.750, 1.781, 2.587, 0.132, 3.480, 0.906, 15, 2.750),
}  # fmt: skip

SAE_J1926: Dict[int, Dict] = {
    dash: {
        "tube_od": _mm(r[0]),
        "thread": f"{r[1]} UN",
        "oring": f"AS568-{r[2]}",
        "oring_cs": _mm(r[3]),
        "oring_id": _mm(r[4]),
        "thread_depth": _mm(r[5]),
        "passage": _mm(r[6]),
        "counterbore_d": _mm(r[7]),
        "counterbore_depth": _mm(r[8]),
        "spot_face": _mm(r[9]),
        "drill_depth": _mm(r[10]),
        "cone_angle": float(r[11]),
        "squareness_d": _mm(r[12]),
    }
    for dash, r in _J1926_IN.items()
}

# ISO 6149-1:2006 Table 1:
# thread: (d2 wide, d2 narrow, d3 ref, d4, d5, L1, L2 min, L3 max, L4 min, Z deg,
#          O-ring ID x CS (ISO 6149-2))
_ISO6149 = {
    "M8x1": (17, 14, 3, 12.5, 9.1, 1.6, 11.5, 1.0, 10.0, 12, (6.1, 1.6)),
    "M10x1": (20, 16, 4.5, 14.5, 11.1, 1.6, 11.5, 1.0, 10.0, 12, (8.1, 1.6)),
    "M12x1.5": (23, 19, 6, 17.5, 13.8, 2.4, 14.0, 1.5, 11.5, 15, (9.3, 2.2)),
    "M14x1.5": (25, 21, 7.5, 19.5, 15.8, 2.4, 14.0, 1.5, 11.5, 15, (11.3, 2.2)),
    "M16x1.5": (28, 24, 9, 22.5, 17.8, 2.4, 15.5, 1.5, 13.0, 15, (13.3, 2.2)),
    "M18x1.5": (30, 26, 11, 24.5, 19.8, 2.4, 17.0, 2.0, 14.5, 15, (15.3, 2.2)),
    "M22x1.5": (33, 29, 14, 27.5, 23.8, 2.4, 18.0, 2.0, 15.5, 15, (19.3, 2.2)),
    "M27x2": (40, 34, 18, 32.5, 29.4, 3.1, 22.0, 2.0, 19.0, 15, (23.6, 2.9)),
    "M30x2": (44, 38, 21, 36.5, 32.4, 3.1, 22.0, 2.0, 19.0, 15, (26.6, 2.9)),
    "M33x2": (49, 43, 23, 41.5, 35.4, 3.1, 22.0, 2.5, 19.0, 15, (29.6, 2.9)),
    "M42x2": (58, 52, 30, 50.5, 44.4, 3.1, 22.5, 2.5, 19.5, 15, (38.6, 2.9)),
    "M48x2": (63, 57, 36, 55.5, 50.4, 3.1, 25.0, 2.5, 22.0, 15, (44.6, 2.9)),
    "M60x2": (74, 67, 44, 65.5, 62.4, 3.1, 27.5, 2.5, 24.5, 15, (56.6, 2.9)),
}  # fmt: skip

ISO_6149: Dict[str, Dict] = {
    t: {
        "thread": t,
        "spot_face": float(r[0]),
        "spot_face_narrow": float(r[1]),
        "passage": float(r[2]),
        "squareness_d": float(r[3]),
        "counterbore_d": float(r[4]),
        "counterbore_depth": float(r[5]),
        "drill_depth": float(r[6]),
        "spot_face_depth_max": float(r[7]),
        "thread_depth": float(r[8]),
        "cone_angle": float(r[9]),
        "oring_id": r[10][0],
        "oring_cs": r[10][1],
        "oring": f"{r[10][0]:g}x{r[10][1]:g}",
    }
    for t, r in _ISO6149.items()
}

# ISO 1179-1:2013 Table 1:
# size: (d2 ref passage, d3 recess, d4 narrow N, d4 wide W, L1 max recess
#        depth, L2 min full thread, L3 min tap drill depth)
_ISO1179 = {
    "1/8": (4.5, 9.8, 15, 17.2, 1.0, 8.5, 10.5),
    "1/4": (7.5, 13.2, 20, 20.7, 1.5, 12.5, 15.5),
    "3/8": (9, 16.7, 23, 24.5, 2.0, 12.5, 15.5),
    "1/2": (14, 21, 28, 29.6, 2.5, 15.0, 19.0),
    "3/4": (18, 26.5, 33, 36.9, 2.5, 16.5, 20.5),
    "1": (23, 33.3, 41, 46.1, 2.5, 19.0, 24.0),
    "1-1/4": (30, 42, 51, 54, 2.5, 21.5, 26.5),
    "1-1/2": (36, 47.9, 56, 60.5, 2.5, 22.5, 27.5),
    "2": (47, 59.7, 76, None, 3.0, 26.0, 31.0),
}  # fmt: skip

ISO_1179: Dict[str, Dict] = {
    s: {
        "thread": f"G{s}",
        "passage": float(r[0]),
        "counterbore_d": float(r[1]),
        "spot_face_narrow": float(r[2]),
        "spot_face": float(r[3] if r[3] is not None else r[2]),
        "counterbore_depth": float(r[4]),
        "thread_depth": float(r[5]),
        "drill_depth": float(r[6]),
        "cone_angle": 45.0,
    }
    for s, r in _ISO1179.items()
}

# NPTF port sizes (ASME B1.20.3; thread data in .threads).
NPTF_SIZES = ("1/8", "1/4", "3/8", "1/2", "3/4", "1")

# Spot-face recess depth cut into a flat face to show the machined spot
# face (the standards set only its minimum diameter).
SPOT_FACE_DEPTH = 0.5
ESTIMATED_PORTS = (
    "spot-face recess depth 0.5 mm on SAE J1926 / ISO 1179 / NPTF ports "
    "(ISO 6149 uses its L3 max); NPTF ports drilled L1 + 3 turns + 1 pitch deep"
)

# Rating of stud ends in these ports (bar). ISO 6149: the ISO 6149-2 (S)
# stud-end column of ISO 8434-1:2018 Table 1. Others: see ESTIMATED.
ISO6149_STUD_BAR = {
    "M8x1": 630, "M10x1": 630, "M12x1.5": 630, "M14x1.5": 630, "M16x1.5": 630,
    "M18x1.5": 630, "M22x1.5": 400, "M27x2": 400, "M30x2": 400, "M33x2": 400,
    "M42x2": 250, "M48x2": 250, "M60x2": 160,
}  # fmt: skip
# SAE J1926-2 heavy-duty stud ends (Parker catalogue 4300 ratings, psi -> bar).
ORB_STUD_BAR = {
    2: 414, 3: 414, 4: 414, 5: 414, 6: 414, 8: 414, 10: 345, 12: 276,
    14: 276, 16: 276, 20: 207, 24: 207, 32: 172,
}  # fmt: skip
# ISO 1179-2 S-series stud ends (type E, elastomeric seal): 630 bar to G1/2,
# 400 bar G3/4 - G1, 250 bar G1-1/4 - G2.
BSPP_STUD_BAR = {
    "1/8": 630, "1/4": 630, "3/8": 630, "1/2": 630, "3/4": 400, "1": 400,
    "1-1/4": 250, "1-1/2": 250, "2": 250,
}  # fmt: skip
# NPTF (SAE J514 pipe-thread connections): 5000 psi to 1/4, falling with size.
NPTF_STUD_BAR = {"1/8": 345, "1/4": 345, "3/8": 276, "1/2": 276, "3/4": 207, "1": 138}
ESTIMATED_STUD_RATINGS = (
    "ORB, BSPP and NPTF stud ratings are vendor-catalogue values (Parker 4300 "
    "/ ISO 1179-2 S series summary), not taken from the standards' own tables"
)

# --------------------------------------------------------------------------- #
# Tube (EN 10305-4) and 24 degree cone connectors (ISO 8434-1)
# --------------------------------------------------------------------------- #

# EN 10305-4 minimum yield strength ReH (MPa) of the hydraulic tube grades.
TUBE_GRADES: Dict[str, float] = {"E235": 235.0, "E355": 355.0}
# DIN 2413 static design factor on yield.
TUBE_SAFETY = 1.5
# EN 10305-4 standard OD x wall combinations used with 24 degree fittings.
TUBE_SIZES: Dict[float, Tuple[float, ...]] = {
    6: (1.0, 1.5), 8: (1.0, 1.5, 2.0), 10: (1.0, 1.5, 2.0), 12: (1.0, 1.5, 2.0),
    14: (1.5, 2.0), 15: (1.5, 2.0), 16: (1.5, 2.0, 2.5), 18: (1.5, 2.0),
    20: (2.0, 2.5, 3.0), 22: (1.5, 2.0, 2.5), 25: (2.5, 3.0), 28: (2.0, 2.5),
    30: (3.0, 4.0), 35: (2.0, 3.0), 38: (4.0, 5.0), 42: (2.0, 3.0),
}  # fmt: skip
# Tube centre-line bend radius (Estimated: the usual 2.5 x OD die for steel
# hydraulic tube; tube benders list 2-3 x OD).
TUBE_MIN_BEND_FACTOR = 2.5

# ISO 8434-1:2018 Table 1: size -> (tube OD, nut thread, working pressure bar,
# ISO 6149 stud thread).
ISO_8434_1: Dict[str, Tuple[float, str, float, str]] = {
    "L6": (6, "M12x1.5", 250, "M10x1"), "L8": (8, "M14x1.5", 250, "M12x1.5"),
    "L10": (10, "M16x1.5", 250, "M14x1.5"), "L12": (12, "M18x1.5", 250, "M16x1.5"),
    "L15": (15, "M22x1.5", 250, "M18x1.5"), "L18": (18, "M26x1.5", 160, "M22x1.5"),
    "L22": (22, "M30x2", 160, "M27x2"), "L28": (28, "M36x2", 100, "M33x2"),
    "L35": (35, "M45x2", 100, "M42x2"), "L42": (42, "M52x2", 100, "M48x2"),
    "S6": (6, "M14x1.5", 630, "M12x1.5"), "S8": (8, "M16x1.5", 630, "M14x1.5"),
    "S10": (10, "M18x1.5", 630, "M16x1.5"), "S12": (12, "M20x1.5", 630, "M18x1.5"),
    "S16": (16, "M24x1.5", 400, "M22x1.5"), "S20": (20, "M30x2", 400, "M27x2"),
    "S25": (25, "M36x2", 400, "M33x2"), "S30": (30, "M42x2", 250, "M42x2"),
    "S38": (38, "M52x2", 250, "M48x2"),
}  # fmt: skip
# Nut width across flats (DIN 3870 / the ISO 8434-1 nut) and tube insertion
# depth from the cone mouth to the tube stop.
NUT24_AF: Dict[str, float] = {
    "L6": 14, "L8": 17, "L10": 19, "L12": 22, "L15": 27, "L18": 32, "L22": 36,
    "L28": 41, "L35": 50, "L42": 60, "S6": 17, "S8": 19, "S10": 22, "S12": 24,
    "S16": 30, "S20": 36, "S25": 46, "S30": 50, "S38": 60,
}  # fmt: skip
TUBE_STOP24: Dict[str, float] = {
    "L6": 7, "L8": 7, "L10": 7, "L12": 7, "L15": 7, "L18": 7.5, "L22": 7.5,
    "L28": 7.5, "L35": 10.5, "L42": 11, "S6": 7, "S8": 7, "S10": 7.5, "S12": 7.5,
    "S16": 8.5, "S20": 10.5, "S25": 12, "S30": 13.5, "S38": 16,
}  # fmt: skip
ESTIMATED_24 = (
    "24 degree cone: cone mouth diameter OD + 2 x (0.18 OD + 1.5) x tan 12 deg; "
    "tube insertion depths and nut heights from vendor catalogues (Parker EO "
    "4100-10 class), cutting-ring length 0.55 OD + 4 mm"
)

# --------------------------------------------------------------------------- #
# ORFS (SAE J1453 / ISO 8434-3) and JIC 37 degree flare (SAE J514)
# --------------------------------------------------------------------------- #

# dash: (tube OD in, nut thread, face O-ring AS568, nut A/F in, working psi)
_ORFS = {
    4: (0.250, "9/16-18", "AS568-011", 11 / 16, 6000),
    6: (0.375, "11/16-16", "AS568-012", 13 / 16, 6000),
    8: (0.500, "13/16-16", "AS568-014", 15 / 16, 6000),
    10: (0.625, "1-14", "AS568-016", 1.125, 6000),
    12: (0.750, "1-3/16-12", "AS568-018", 1.375, 6000),
    16: (1.000, "1-7/16-12", "AS568-021", 1.625, 4000),
    20: (1.250, "1-11/16-12", "AS568-025", 1.875, 3000),
    24: (1.500, "2-12", "AS568-029", 2.250, 3000),
}  # fmt: skip
ORFS: Dict[int, Dict] = {
    d: {
        "tube_od": _mm(r[0]),
        "thread": f"{r[1]} UN",
        "oring": r[2],
        "nut_af": _mm(r[3]),
        "pressure_bar": round(r[4] * 0.0689476),
    }
    for d, r in _ORFS.items()
}

# dash: (tube OD in, nut thread, nut A/F in, working psi (SAE J514 Table 1,
# steel))
_JIC = {
    4: (0.250, "7/16-20", 9 / 16, 5000), 5: (0.3125, "1/2-20", 5 / 8, 5000),
    6: (0.375, "9/16-18", 11 / 16, 5000), 8: (0.500, "3/4-16", 7 / 8, 4500),
    10: (0.625, "7/8-14", 1.0, 3500), 12: (0.750, "1-1/16-12", 1.25, 3500),
    16: (1.000, "1-5/16-12", 1.5, 3000), 20: (1.250, "1-5/8-12", 2.0, 2500),
    24: (1.500, "1-7/8-12", 2.25, 2000), 32: (2.000, "2-1/2-12", 2.875, 1500),
}  # fmt: skip
JIC: Dict[int, Dict] = {
    d: {
        "tube_od": _mm(r[0]),
        "thread": f"{r[1]} UN",
        "nut_af": _mm(r[2]),
        "pressure_bar": round(r[3] * 0.0689476),
    }
    for d, r in _JIC.items()
}
ESTIMATED_ORFS_JIC = (
    "ORFS / JIC nut A/F and ORFS working pressures from vendor catalogues "
    "(Parker Seal-Lok / Triple-Lok); ORFS face groove from the stdlib face-seal "
    "gland rule; JIC nose length 1.2 x thread pitch x 4"
)

# --------------------------------------------------------------------------- #
# Hose
# --------------------------------------------------------------------------- #

# type -> dash -> (ID mm, OD mm, working pressure bar, min bend radius mm)
HOSES: Dict[str, Dict[int, Tuple[float, float, float, float]]] = {
    # EN 853 1SN (one wire braid); = SAE 100R1AT dimensionally.
    "1SN": {
        4: (6.4, 13.4, 225, 100), 5: (7.9, 15.0, 215, 115), 6: (9.5, 17.4, 180, 130),
        8: (12.7, 20.6, 160, 180), 10: (15.9, 23.7, 130, 200), 12: (19.0, 27.7, 105, 240),
        16: (25.4, 35.6, 88, 300), 20: (31.8, 43.5, 63, 420), 24: (38.1, 50.6, 50, 500),
        32: (50.8, 64.0, 40, 630),
    },
    # EN 853 2SN (two wire braids).
    "2SN": {
        4: (6.4, 15.0, 400, 100), 5: (7.9, 16.6, 350, 115), 6: (9.5, 19.0, 330, 130),
        8: (12.7, 22.2, 275, 180), 10: (15.9, 25.4, 250, 200), 12: (19.0, 29.3, 215, 240),
        16: (25.4, 38.1, 165, 300), 20: (31.8, 48.3, 125, 420), 24: (38.1, 54.6, 90, 500),
        32: (50.8, 67.3, 80, 630),
    },
    # EN 857 2SC (compact two wire braids).
    "2SC": {
        4: (6.4, 13.9, 400, 50), 5: (7.9, 15.4, 350, 55), 6: (9.5, 17.6, 330, 65),
        8: (12.7, 21.0, 275, 90), 10: (15.9, 24.6, 250, 100), 12: (19.0, 28.4, 215, 120),
        16: (25.4, 36.4, 165, 150),
    },
    # SAE J517 100R1AT (psi ratings 3000 .. 375).
    "R1AT": {
        4: (6.4, 13.4, 207, 102), 5: (7.9, 15.0, 172, 114), 6: (9.5, 17.4, 155, 127),
        8: (12.7, 20.6, 138, 178), 10: (15.9, 23.7, 103, 203), 12: (19.0, 27.7, 86, 241),
        16: (25.4, 35.6, 69, 305), 20: (31.8, 43.5, 43, 419), 24: (38.1, 50.6, 34, 508),
        32: (50.8, 64.0, 26, 635),
    },
    # SAE J517 100R2AT (psi ratings 5800 .. 1175).
    "R2AT": {
        4: (6.4, 15.0, 400, 102), 5: (7.9, 16.6, 345, 114), 6: (9.5, 19.0, 330, 127),
        8: (12.7, 22.2, 276, 178), 10: (15.9, 25.4, 250, 203), 12: (19.0, 29.3, 215, 241),
        16: (25.4, 38.1, 165, 305), 20: (31.8, 48.3, 125, 419), 24: (38.1, 54.6, 90, 508),
        32: (50.8, 67.3, 80, 635),
    },
    # SAE J517 100R12 (4000 psi -6 .. -16, four spiral wires).
    "R12": {
        6: (9.5, 20.3, 276, 89), 8: (12.7, 23.8, 276, 127), 10: (15.9, 27.4, 276, 165),
        12: (19.0, 31.8, 276, 191), 16: (25.4, 38.5, 276, 241), 20: (31.8, 46.2, 207, 305),
        24: (38.1, 54.5, 172, 381), 32: (50.8, 69.1, 172, 508),
    },
}  # fmt: skip
HOSE_STANDARD = {
    "1SN": "EN 853 1SN", "2SN": "EN 853 2SN", "2SC": "EN 857 2SC",
    "R1AT": "SAE J517 100R1AT", "R2AT": "SAE J517 100R2AT", "R12": "SAE J517 100R12",
}  # fmt: skip
ESTIMATED_HOSE = (
    "hose outside diameters are nominal catalogue values (the standards give "
    "a min/max band); crimp ferrule length 2.2 x hose OD, ferrule OD = hose OD + 4 mm"
)

# --------------------------------------------------------------------------- #
# ISO 4401 valve mounting surfaces
# --------------------------------------------------------------------------- #

# size -> {"ports": {name: (x, y, max dia)}, "bolts": [(name, x, y, thread)],
#          "pins": [(name, x, y, dia)], "face": (min x, min y), "code": ...}
ISO_4401: Dict[str, Dict] = {
    "03": {
        "code": "ISO 4401-03-02-0-05",
        "ports": {"P": (21.5, 25.9, 7.5), "A": (12.7, 15.5, 7.5),
                  "B": (30.2, 15.5, 7.5), "T": (21.5, 5.1, 7.5)},
        "bolts": [("F1", 0.0, 0.0, "M5x0.8"), ("F2", 40.5, -0.75, "M5x0.8"),
                  ("F3", 40.5, 31.75, "M5x0.8"), ("F4", 0.0, 31.0, "M5x0.8")],
        "pins": [("G", 33.0, 31.75, 4.0)],
        "face": (51.0, 45.0),
        "bolt_depth": 10.0,
    },
    "05": {
        "code": "ISO 4401-05-04-0-05",
        "ports": {"P": (27.0, 6.3, 11.2), "A": (16.7, 21.4, 11.2),
                  "B": (37.3, 21.4, 11.2), "T": (3.2, 32.5, 11.2),
                  "T1": (50.8, 32.5, 11.2)},
        "bolts": [("F1", 0.0, 0.0, "M6x1"), ("F2", 54.0, 0.0, "M6x1"),
                  ("F3", 54.0, 46.0, "M6x1"), ("F4", 0.0, 46.0, "M6x1")],
        "pins": [],
        "face": (72.0, 62.0),
        "bolt_depth": 16.0,
    },
    "07": {
        "code": "ISO 4401-07-07-0-05",
        "ports": {"P": (50.0, 14.3, 17.5), "T": (18.3, 14.3, 17.5),
                  "A": (34.1, 55.6, 17.5), "B": (65.9, 55.6, 17.5),
                  "X": (76.6, 15.9, 6.3), "Y": (88.1, 57.2, 6.3)},
        "bolts": [("F1", 0.0, 0.0, "M10x1.5"), ("F2", 101.6, 0.0, "M10x1.5"),
                  ("F3", 101.6, 69.9, "M10x1.5"), ("F4", 0.0, 69.9, "M10x1.5"),
                  ("F5", 34.1, -1.6, "M6x1"), ("F6", 50.0, 71.5, "M6x1")],
        "pins": [("G1", 76.6, 0.0, 4.0), ("G2", 18.3, 69.9, 4.0)],
        "face": (122.0, 91.0),
        "bolt_depth": 17.0,
    },
    "08": {
        "code": "ISO 4401-08-08-0-05",
        "ports": {"P": (77.0, 17.5, 23.4), "T": (29.4, 17.5, 23.4),
                  "A": (53.2, 74.6, 23.4), "B": (94.5, 74.6, 23.4),
                  "X": (17.5, 73.0, 11.2), "Y": (112.7, 19.0, 11.2)},
        "bolts": [("F1", 0.0, 0.0, "M12x1.75"), ("F2", 130.2, 0.0, "M12x1.75"),
                  ("F3", 130.2, 92.1, "M12x1.75"), ("F4", 0.0, 92.1, "M12x1.75"),
                  ("F5", 53.2, 0.0, "M12x1.75"), ("F6", 77.0, 92.1, "M12x1.75")],
        "pins": [("G1", 94.5, -4.8, 7.5), ("G2", 29.4, 96.9, 7.5)],
        "face": (154.0, 116.0),
        "bolt_depth": 20.0,
    },
}  # fmt: skip
ESTIMATED_4401 = (
    "size 03 face height 45 mm and size 05 face height 62 mm (the minimum "
    "face is published one way); size 08 pilot ports X / Y, bolts F5 / F6 "
    "and pins G1 / G2 placed from the vendor drawings' coordinate lists "
    "(Eaton / Weber) without a published per-hole table; L ports omitted"
)

# --------------------------------------------------------------------------- #
# Cylinders: ISO 6020-2 (160 bar compact tie-rod) and ISO 6022 (250 bar)
# --------------------------------------------------------------------------- #

# Rod KK (6g) and thread length A per rod diameter (ISO 6020-2:2015 Table 1,
# the full-size thread of each rod).
ROD_THREADS: Dict[int, Tuple[str, float]] = {
    12: ("M10x1.25", 14), 14: ("M12x1.25", 16), 18: ("M14x1.5", 18),
    22: ("M16x1.5", 22), 28: ("M20x1.5", 28), 36: ("M27x2", 36),
    45: ("M33x2", 45), 56: ("M42x2", 56), 70: ("M48x2", 63),
    90: ("M64x3", 85), 110: ("M80x3", 95), 140: ("M100x3", 112),
}  # fmt: skip

# bore: rods, E, Y, PJ, EE (2015 Table 1 / 1991 Table 1), WF, ZJ, TO, FB, R,
# UO (1991 Tables 2-3), F, VE (ME5), MP1/MP3: CB, EW, CD, MR, L (Tables 4-5),
# TG + tie-rod thread (Estimated, see below).
_ISO6020 = {
    25: ((12, 18), 40, 50, 53, "1/4", 25, 114, 51, 5.5, 27, 65, 10, 16, 12, 12, 10, 12, 13, 28.3, "M5x0.8"),
    32: ((14, 22), 45, 60, 56, "1/4", 35, 128, 58, 6.6, 33, 70, 10, 22, 16, 16, 12, 17, 19, 33.2, "M6x1"),
    40: ((18, 22, 28), 63, 62, 73, "3/8", 35, 153, 87, 11, 41, 110, 10, 22, 20, 20, 14, 17, 19, 41.7, "M8x1"),
    50: ((22, 28, 36), 75, 67, 74, "1/2", 41, 159, 105, 14, 52, 130, 16, 25, 30, 30, 20, 29, 32, 52.3, "M12x1.25"),
    63: ((28, 36, 45), 90, 71, 80, "1/2", 48, 168, 117, 14, 65, 145, 16, 29, 30, 30, 20, 29, 32, 64.3, "M12x1.25"),
    80: ((36, 45, 56), 115, 77, 93, "3/4", 51, 190, 149, 18, 83, 180, 20, 29, 40, 40, 28, 34, 39, 82.7, "M16x1.5"),
    100: ((45, 56, 70), 130, 82, 101, "3/4", 57, 203, 162, 18, 97, 200, 22, 32, 50, 50, 36, 50, 54, 96.9, "M16x1.5"),
    125: ((56, 70, 90), 165, 86, 117, "1", 57, 232, 208, 22, 126, 250, 22, 32, 60, 60, 45, 53, 57, 125.9, "M22x1.5"),
    160: ((70, 90, 110), 205, 86, 130, "1", 57, 245, 253, 26, 155, 300, 25, 32, 70, 70, 56, 59, 63, 154.9, "M27x2"),
    200: ((90, 110, 140), 245, 98, 165, "1-1/4", 57, 299, 300, 33, 190, 360, 25, 32, 80, 80, 70, 78, 82, 190.2, "M30x2"),
}  # fmt: skip
ISO_6020_2: Dict[int, Dict] = {
    bore: dict(
        zip(
            ("rods", "E", "Y", "PJ", "EE", "WF", "ZJ", "TO", "FB", "R", "UO", "F",
             "VE", "CB", "EW", "CD", "MR", "L", "TG", "tie_rod"),
            r,
        )
    )
    for bore, r in _ISO6020.items()
}  # fmt: skip
# MS2 side lugs: SB hole, ST lug height, SW lug width from body, TS hole
# spacing across, US overall width, XS shoulder-to-first-hole (Parker HMI
# catalogue HY07-1150 values; Estimated).
_MS2 = {
    25: (6.6, 8.5, 8, 54, 72, 33), 32: (9, 12.5, 10, 63, 84, 45),
    40: (11, 12.5, 10, 83, 103, 45), 50: (14, 19, 13, 102, 127, 54),
    63: (18, 26, 17, 124, 161, 65), 80: (18, 26, 17, 149, 186, 68),
    100: (26, 32, 22, 172, 216, 79), 125: (26, 32, 22, 210, 254, 79),
    160: (33, 38, 29, 260, 318, 86), 200: (39, 44, 35, 311, 381, 92),
}  # fmt: skip
ISO_6020_MS2: Dict[int, Dict] = {
    b: dict(zip(("SB", "ST", "SW", "TS", "US", "XS"), r)) for b, r in _MS2.items()
}
ESTIMATED_6020 = (
    "tie-rod pitch TG and tie-rod threads, MS2 lug dimensions (Parker HMI "
    "catalogue); ME5 flange thickness F for bores 80-125; head length "
    "2 (Y - WF), cap length 2 x (cap port distance); gland and piston lengths; "
    "rod-end thread uses the full-size KK of each rod"
)
ISO6020_PRESSURE_BAR = 160.0

# ISO 6022:2006 Table 1: bore: (rods, ZJ, KK, A, VE, WF)
_ISO6022 = {
    50: ((32, 36), 240, "M27x2", 36, 29, 47), 63: ((40, 45), 270, "M33x2", 45, 32, 53),
    80: ((50, 56), 300, "M42x2", 56, 36, 60), 100: ((63, 70), 335, "M48x2", 63, 41, 68),
    125: ((80, 90), 390, "M64x3", 85, 45, 76), 140: ((90, 100), 425, "M72x3", 90, 48, 76),
    160: ((100, 110), 460, "M80x3", 95, 50, 85), 180: ((110, 125), 497, "M90x3", 106, 55, 95),
    200: ((125, 140), 540, "M100x3", 112, 61, 101), 250: ((160, 180), 640, "M125x4", 125, 71, 113),
    320: ((200, 220), 750, "M160x4", 160, 88, 136),
}  # fmt: skip
ISO_6022: Dict[int, Dict] = {
    b: dict(zip(("rods", "ZJ", "KK", "A", "VE", "WF"), r)) for b, r in _ISO6022.items()
}
ISO6022_PRESSURE_BAR = 250.0
ESTIMATED_6022 = (
    "envelope OD 1.45 x bore + 30, head flange (MF3) OD 1.9 x bore + 40 and "
    "thickness 0.25 x bore + 15, ports (ISO 6149 metric, one size per bore) "
    "and MP5 eye (pin 0.5 x bore) are estimates; ISO 6022 Tables 2-5 not used"
)

# --------------------------------------------------------------------------- #
# Power unit interfaces
# --------------------------------------------------------------------------- #

# SAE J744 two-bolt flanges: code -> (pilot dia, pilot depth, bolt spacing,
# bolt hole, keyed shaft dia, shaft length).
SAE_J744: Dict[str, Tuple[float, float, float, float, float, float]] = {
    "A": (82.55, 6.35, 106.4, 11.1, 15.875, 31.75),
    "B": (101.6, 9.65, 146.0, 14.3, 22.225, 41.3),
}
# IEC 60072-1 B5 flanges: frame -> (flange code, P outer, M PCD, N spigot,
# S hole, T spigot depth, shaft D, shaft E).
IEC_FLANGE: Dict[int, Tuple[str, float, float, float, float, float, float, float]] = {
    90: ("FF165", 200, 165, 130, 12, 3.5, 24, 50),
    100: ("FF215", 250, 215, 180, 14.5, 4, 28, 60),
    112: ("FF215", 250, 215, 180, 14.5, 4, 28, 60),
    132: ("FF265", 300, 265, 230, 14.5, 4, 38, 80),
}
# Motor body length behind the flange (Estimated; typical 4-pole cast
# iron IE3 motors).
MOTOR_LENGTH: Dict[int, float] = {90: 330, 100: 370, 112: 390, 132: 460}
MOTOR_KW: Dict[int, float] = {90: 1.5, 100: 3.0, 112: 4.0, 132: 7.5}

# Flow velocity limits (m/s).
VELOCITY_LIMITS: Dict[str, float] = {"suction": 1.2, "return": 3.0, "pressure": 5.0}
