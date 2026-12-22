"""Dimension tables, each with its source. Lengths in mm, masses in g.

Sources (public datasheets; dimensions only):

* ISO 15552 profile cylinders: Festo "Standards-based cylinders DSBG, to
  ISO 15552" catalogue 2025/05, Datasheet - Dimensions (columns A, B, BG, E,
  EE, G, L2, L3, L7, L8, MM, PL, RT, TG, VA, VD, WH, ZJ, ZM, beta1..3, KK),
  https://docs.rs-online.com/c20a/A700000014064941.pdf ; cross-checked
  against Tameson "Cylinders ISO 15552" sheet
  https://storage.tameson.com/asset/Products/Manuals/EN/cylinders-15552.pdf
  (KK, MM, B, AM, WH, ZJ, EE, TG, SW, RT agree). The ISO 15552 interface
  dimensions are the same for every vendor; ``E`` and ``L2`` / ``L3`` / ``L7``
  are DSBG values. Masses: Festo DSBC data sheets (DSBC-50 part 1463766,
  https://docs.rs-online.com/8476/A700000014456162.pdf ; DSBC-125-400
  part 8165678, https://docs.rs-online.com/f1c1/A700000013130595.pdf).
* ISO 15552 mountings: same DSBG catalogue, Accessories: foot HNC, flange
  FNC, trunnion flange ZNCF, trunnion support LNZG, swivel flanges SNC
  (clevis, ISO MP2) and SNCL (eye, ISO MP4), with masses.
* ISO 8140 rod clevis (AP2): ISO 8140:2018 Table 1 (KK, AV, CK, CE, CL, CM,
  LE, ER), https://cdn.standards.iteh.ai/samples/72169/e9bfd016ccf5477aab6f78096769e174/ISO-8140-2018.pdf
* ISO 8139 rod end spherical eye: ISO 8139:1991 Table 1 (KK, CN, EN, CE, ER,
  LE, AX, tilt 4 deg), https://cdn.standards.iteh.ai/samples/15221/8f3918ee944a4a84b92c506b08852f34/ISO-8139-1991.pdf
* ISO 6432 round cylinders: Festo "Round cylinders DSNU" catalogue 2025/05,
  Datasheet - Dimensions DSNU-8 ... 25 (AM, B, BE, BF, CD, D, D4, E, EE, EW,
  G, KK, KV, KW, MM, L, L2, PL, VD, WF, XC, ZJ, beta1),
  https://docs.rs-online.com/c894/A700000014065005.pdf
* ISO 21287 compact cylinders: Festo "Compact cylinders ADN, to ISO 21287"
  catalogue 2023/05, Dimensions - Basic version and Variants (BG, E, EE, MM,
  PL, RT, TG, ZA, ZB, KF, AF, KK, A),
  https://cdn.shopify.com/s/files/1/0049/4855/7914/files/ADN_EN.pdf
* SMC CJ2 round cylinders: SMC "Air Cylinder CJ2 Series" catalogue,
  Dimensions - Basic (B), https://static.smc.eu/pdf/cj2.pdf
* Push-in fittings: SMC "10-KQ2 Metric Size One-touch Fittings" catalogue
  (dimensions as KQ2), male connector KQ2H (sealant), male elbow KQ2L
  (sealant), union tee KQ2T, bulkhead union KQ2E,
  https://ca01.smcworld.com/catalog/Clean-en/mpv/cat02-23-ft-kq2_en/data/cat02-23-ft-kq2_en.pdf
* Tubing: SMC TU polyurethane (min. bending radius, 20 degC) and SMC T
  nylon catalogue https://static.smc.eu/pdf/T_EU.pdf (T series figures as
  reported for T0604 / T0806 / T1075 / T1209: 24 / 48 / 60 / 75 mm).
* ISO 5599-1 valve interface: ISO 5599-1:1989 Table 1 (sizes 1-3: L1, LT,
  W, X, Y, T, orifice area),
  https://cdn.standards.iteh.ai/samples/11670/ab79e5d886d3468682115717cbedbc43/ISO-5599-1-1989.pdf
* FRL: SMC "Modular F.R.L. Units AC10 to AC60" catalogue, Dimensions
  (A, B, C, F, G, J, P1, P2, masses),
  https://docs.rs-online.com/8c24/A700000013416186.pdf
"""

from __future__ import annotations

from typing import Any, Dict

__all__ = [
    "ADN",
    "AC_FRL",
    "CJ2",
    "DSNU",
    "FNC",
    "HNC",
    "ISO15552",
    "ISO5599",
    "ISO8139",
    "ISO8140",
    "KQ2H",
    "KQ2L",
    "KQ2T",
    "KQ2E",
    "LNZG",
    "SNC",
    "SNCL",
    "TUBING",
    "ZNCF",
]

# --------------------------------------------------------------------------- #
# ISO 15552 (Festo DSBG catalogue datasheet; ISO interface dimensions)
# --------------------------------------------------------------------------- #
# A = rod thread length (AM), B = front spigot (d11), BG = min thread depth of
# RT, E = end-cap square, EE = port, G = port boss length, L8 = body length at
# zero stroke, MM = rod, PL = port centre from end face, RT = mounting thread,
# TG = mounting pattern, VA = spigot height, VD = rod shoulder to spigot face,
# WH = front face to rod end, ZJ = rear face to rod end, ZM = through-rod
# overall, SW = rod flats (beta1), NUT = rod nut A/F (beta2), KK = rod thread.
ISO15552: Dict[int, Dict[str, Any]] = {
    32: dict(A=22, B=30, BG=16, E=45, EE="G1/8", G=28, L8=94, MM=12, PL=19.5,
             RT="M6", TG=32.5, VA=4, VD=10, WH=25, ZJ=119.1, ZM=146.1, SW=10,
             NUT=17, KK="M10x1.25"),
    40: dict(A=24, B=35, BG=16, E=54, EE="G1/4", G=33, L8=105, MM=16, PL=22.5,
             RT="M6", TG=38, VA=4, VD=10.5, WH=28.7, ZJ=133.9, ZM=164.8, SW=13,
             NUT=19, KK="M12x1.25"),
    50: dict(A=32, B=40, BG=16, E=64, EE="G1/4", G=33, L8=106, MM=20, PL=22.5,
             RT="M8", TG=46.5, VA=4, VD=11.5, WH=35.6, ZJ=141.8, ZM=179.8, SW=17,
             NUT=24, KK="M16x1.5"),
    63: dict(A=32, B=45, BG=16, E=75, EE="G3/8", G=40.5, L8=121, MM=20, PL=27.5,
             RT="M8", TG=56.5, VA=4, VD=15, WH=35.9, ZJ=157.1, ZM=195.4, SW=17,
             NUT=24, KK="M16x1.5"),
    80: dict(A=40, B=45, BG=17, E=93, EE="G3/8", G=43, L8=128, MM=25, PL=30,
             RT="M10", TG=72, VA=4, VD=15.7, WH=45.4, ZJ=173.6, ZM=221, SW=22,
             NUT=30, KK="M20x1.5"),
    100: dict(A=40, B=55, BG=17, E=110, EE="G1/2", G=48, L8=138, MM=25, PL=31.5,
              RT="M10", TG=89, VA=4, VD=19.2, WH=49.3, ZJ=187.5, ZM=238.8, SW=22,
              NUT=30, KK="M20x1.5"),
    125: dict(A=54, B=60, BG=20, E=136, EE="G1/2", G=44.7, L8=160, MM=32, PL=22.5,
              RT="M12", TG=110, VA=6, VD=20.5, WH=64.1, ZJ=225, ZM=290, SW=27,
              NUT=41, KK="M27x2"),
}  # fmt: skip

# Festo DSBC data sheets: (basic weight 0 mm stroke, + per 10 mm, moving
# mass 0 mm stroke, + per 10 mm), g.
DSBC_MASS: Dict[int, tuple] = {
    50: (1190, 56, 365, 25),
    125: (6768, 247, 2245, 63),
}

# Foot mounting HNC (ISO 15552 MS1): AB hole, AH axis height, AO hole edge
# distance, AT thickness, AU foot length from cap face, SA overall (both
# feet, +stroke), TR hole spacing across, US width, XA, XS; mass g.
HNC: Dict[int, Dict[str, Any]] = {
    32: dict(AB=7, AH=32, AO=6.5, AT=4, AU=24, SA=142, TR=32, US=45, XA=143.1, XS=46, mass=144),
    40: dict(AB=10, AH=36, AO=9, AT=4, AU=28, SA=161, TR=36, US=54, XA=161.9, XS=52.7, mass=193),
    50: dict(AB=10, AH=45, AO=9.5, AT=5, AU=32, SA=170, TR=45, US=64, XA=173.8, XS=62.6, mass=353),
    63: dict(AB=10, AH=50, AO=12.5, AT=5, AU=32, SA=185, TR=50, US=75, XA=189.1, XS=62.9, mass=436),
    80: dict(AB=12, AH=63, AO=15, AT=6, AU=41, SA=210, TR=63, US=93, XA=214.6, XS=80.4, mass=829),
    100: dict(AB=14.5, AH=71, AO=17.5, AT=6, AU=41, SA=220, TR=75, US=110, XA=228.5, XS=84.3, mass=1009),
    125: dict(AB=16.5, AH=90, AO=22, AT=8, AU=45, SA=250, TR=90, US=131, XA=270, XS=102, mass=1902),
}  # fmt: skip

# Flange mounting FNC (ISO MF1 / MF2): E height, FB hole (H13), MF
# thickness, R hole spacing (vertical), TF hole spacing (horizontal), UF
# length, W, ZF; mass g.
FNC: Dict[int, Dict[str, Any]] = {
    32: dict(E=45, FB=7, MF=10, R=32, TF=64, UF=80, W=16, ZF=129.1, mass=221),
    40: dict(E=54, FB=9, MF=10, R=36, TF=72, UF=90, W=18.7, ZF=143.9, mass=291),
    50: dict(E=65, FB=9, MF=12, R=45, TF=90, UF=110, W=23.6, ZF=153.8, mass=536),
    63: dict(E=75, FB=9, MF=12, R=50, TF=100, UF=120, W=23.9, ZF=169.1, mass=679),
    80: dict(E=93, FB=12, MF=16, R=63, TF=126, UF=150, W=29.4, ZF=189.6, mass=1495),
    100: dict(E=110, FB=14, MF=16, R=75, TF=150, UF=175, W=33.3, ZF=203.5, mass=2041),
    125: dict(E=132, FB=16, MF=20, R=90, TF=180, UF=210, W=45, ZF=245, mass=3775),
}  # fmt: skip

# Swivel flange SNC (ISO MP2, double clevis): CG slot (H14), CP overall
# width (h14), E, EK pin (H9), FL cap face to pin, L pin to end, SR end
# radius; mass g (die-cast aluminium).
SNC: Dict[int, Dict[str, Any]] = {
    32: dict(CG=14, CP=34, E=45, EK=10, FL=22, L=13, SR=10, mass=93),
    40: dict(CG=16, CP=40, E=54, EK=12, FL=25, L=16, SR=12, mass=140),
    50: dict(CG=21, CP=45, E=64, EK=16, FL=27, L=16, SR=12, mass=234),
    63: dict(CG=21, CP=51, E=75, EK=16, FL=32, L=21, SR=16, mass=331),
    80: dict(CG=25, CP=65, E=93, EK=20, FL=36, L=22, SR=16, mass=618),
    100: dict(CG=25, CP=75, E=110, EK=20, FL=41, L=27, SR=20, mass=865),
    125: dict(CG=37, CP=97, E=131, EK=30, FL=50, L=30, SR=25, mass=1728),
}  # fmt: skip

# Swivel flange SNCL (ISO MP4, single eye): CD bore (H9), EW eye width
# (h12), FL, L, MR end radius; mass g.
SNCL: Dict[int, Dict[str, Any]] = {
    32: dict(CD=10, E=45, EW=26, FL=22, L=13, MR=10, mass=71),
    40: dict(CD=12, E=54, EW=28, FL=25, L=16, MR=12, mass=95),
    50: dict(CD=12, E=64, EW=32, FL=27, L=16, MR=12, mass=158),
    63: dict(CD=16, E=75, EW=40, FL=32, L=21, MR=16, mass=225),
    80: dict(CD=16, E=93, EW=50, FL=36, L=22, MR=16, mass=436),
    100: dict(CD=20, E=110, EW=60, FL=41, L=27, MR=20, mass=606),
    125: dict(CD=25, E=131, EW=70, FL=50, L=30, MR=25, mass=1135),
}  # fmt: skip

# Trunnion flange ZNCF (ISO MT4 style flange trunnion): C2 across pins, TD
# pin (e9), TK flange thickness, TL pin length, TM between pin shoulders,
# US height; mass g (stainless casting).
ZNCF: Dict[int, Dict[str, Any]] = {
    32: dict(C2=71, C3=86, TD=12, TK=16, TL=12, TM=50, US=45, mass=150),
    40: dict(C2=87, C3=105, TD=16, TK=20, TL=16, TM=63, US=54, mass=285),
    50: dict(C2=99, C3=117, TD=16, TK=24, TL=16, TM=75, US=64, mass=473),
    63: dict(C2=116, C3=136, TD=20, TK=24, TL=20, TM=90, US=75, mass=687),
    80: dict(C2=136, C3=156, TD=20, TK=28, TL=20, TM=110, US=93, mass=1296),
    100: dict(C2=164, C3=189, TD=25, TK=38, TL=25, TM=132, US=110, mass=2254),
    125: dict(C2=192, C3=217, TD=25, TK=50, TL=25, TM=160, US=131, mass=3484),
}  # fmt: skip

# Trunnion support LNZG (pair): CR bore (D11), DA counterbore (H13), FK bore
# axis height above the bearing face, FN length, FS, H1 base height, HB
# hole (H13), KE counterbore depth, NH, TH hole spacing, UL overall width;
# keyed by trunnion pin d; mass g (one support).
LNZG: Dict[int, Dict[str, Any]] = {
    12: dict(CR=12, DA=11, FK=15, FN=30, FS=10.5, H1=15, HB=6.6, KE=6.8, NH=18, TH=32, UL=46, mass=83),
    16: dict(CR=16, DA=15, FK=18, FN=36, FS=12, H1=18, HB=9, KE=9, NH=21, TH=36, UL=55, mass=129),
    20: dict(CR=20, DA=18, FK=20, FN=40, FS=13, H1=20, HB=11, KE=11, NH=23, TH=42, UL=65, mass=178),
    25: dict(CR=25, DA=20, FK=25, FN=50, FS=16, H1=24.5, HB=14, KE=13, NH=28.5, TH=50, UL=75, mass=306),
}  # fmt: skip

# --------------------------------------------------------------------------- #
# Rod-end attachments
# --------------------------------------------------------------------------- #
# ISO 8140:2018 rod clevis: AV min thread engagement, CK pin (H9), CE thread
# face to pin centre, CL outer width, CM slot (+0.15 .. +0.6), LE min slot
# depth from pin, ER max end radius.
ISO8140: Dict[str, Dict[str, float]] = {
    "M4": dict(AV=8, CK=4, CE=16, CL=8, CM=4, LE=8, ER=6.5),
    "M6": dict(AV=12, CK=6, CE=24, CL=12, CM=6, LE=12, ER=9.5),
    "M8": dict(AV=16, CK=8, CE=32, CL=16, CM=8, LE=16, ER=13),
    "M10x1.25": dict(AV=20, CK=10, CE=40, CL=20, CM=10, LE=20, ER=16),
    "M12x1.25": dict(AV=22, CK=12, CE=48, CL=24, CM=12, LE=24, ER=19),
    "M16x1.5": dict(AV=28, CK=16, CE=64, CL=32, CM=16, LE=32, ER=25),
    "M20x1.5": dict(AV=33, CK=20, CE=80, CL=40, CM=20, LE=40, ER=32),
    "M27x2": dict(AV=51, CK=30, CE=110, CL=55, CM=30, LE=54, ER=45),
}  # fmt: skip

# ISO 8139:1991 rod end spherical eye: CN bore (H9), EN width (h12), CE
# thread face to eye centre, ER max eye radius, LE min, AX min thread depth.
ISO8139: Dict[str, Dict[str, float]] = {
    "M4": dict(CN=5, EN=8, CE=27, ER=10, LE=9, AX=10),
    "M6": dict(CN=6, EN=9, CE=30, ER=11, LE=10, AX=12),
    "M8": dict(CN=8, EN=12, CE=36, ER=13, LE=12, AX=16),
    "M10x1.25": dict(CN=10, EN=14, CE=43, ER=15, LE=14, AX=20),
    "M12x1.25": dict(CN=12, EN=16, CE=50, ER=17, LE=16, AX=22),
    "M16x1.5": dict(CN=16, EN=21, CE=64, ER=22, LE=21, AX=28),
    "M20x1.5": dict(CN=20, EN=25, CE=77, ER=26, LE=25, AX=33),
    "M27x2": dict(CN=30, EN=37, CE=110, ER=36, LE=35, AX=51),
}  # fmt: skip
ISO8139_TILT_DEG = 4.0

# --------------------------------------------------------------------------- #
# ISO 6432 round cylinders (Festo DSNU-8 ... 25 datasheet)
# --------------------------------------------------------------------------- #
# AM rod thread length, B nose spigot (h8), BE nose thread, BF nose thread
# length, CD rear eye bore (H9), D end-cap diameter, D4 barrel OD, EE port,
# EW rear eye width, KK rod thread, KV mounting-nut A/F, KW nut height, MM
# rod, L rear eye length behind the cap, L2 cap-to-cap length, PL port
# centre from end face, WF nose face to rod end, XC eye centre to rod end,
# ZJ rear face to rod end, SW rod flats (beta1, None = round).
DSNU: Dict[int, Dict[str, Any]] = {
    8: dict(AM=12, B=12, BE="M12x1.25", BF=12, CD=4, D=16, D4=9.3, EE="M5", EW=8,
            KK="M4", KV=19, KW=6, MM=4, L=6, L2=46, PL=6, WF=16, XC=64, ZJ=62, SW=None),
    10: dict(AM=12, B=12, BE="M12x1.25", BF=12, CD=4, D=16, D4=11.3, EE="M5", EW=8,
             KK="M4", KV=19, KW=6, MM=4, L=6, L2=46, PL=6, WF=16, XC=64, ZJ=62, SW=None),
    12: dict(AM=16, B=16, BE="M16x1.5", BF=17, CD=6, D=20, D4=13.3, EE="M5", EW=12,
             KK="M6", KV=24, KW=8, MM=6, L=9, L2=50, PL=6, WF=22, XC=75, ZJ=72, SW=5),
    16: dict(AM=16, B=16, BE="M16x1.5", BF=17, CD=6, D=20, D4=17.3, EE="M5", EW=12,
             KK="M6", KV=24, KW=8, MM=6, L=9, L2=56, PL=6, WF=22, XC=82, ZJ=78, SW=5),
    20: dict(AM=20, B=22, BE="M22x1.5", BF=20, CD=8, D=30, D4=21.3, EE="G1/8", EW=16,
             KK="M8", KV=32, KW=11, MM=8, L=12, L2=68, PL=8.2, WF=24, XC=95, ZJ=92, SW=7),
    25: dict(AM=22, B=22, BE="M22x1.5", BF=22, CD=8, D=30, D4=26.5, EE="G1/8", EW=16,
             KK="M10x1.25", KV=32, KW=11, MM=10, L=12, L2=69.5, PL=8.2, WF=28, XC=104,
             ZJ=97.5, SW=9),
}  # fmt: skip

# --------------------------------------------------------------------------- #
# ISO 21287 compact cylinders (Festo ADN basic version, female rod thread)
# --------------------------------------------------------------------------- #
# E body square (+0.3), ZA body length at zero stroke, WH rod protrusion
# (ZB - ZA), MM rod, RT mounting thread at TG (through, tapped both ends),
# BG min thread depth, EE port, PL port centre from end face, KF female rod
# thread, AF min depth; KK / A male rod thread variant and its length.
ADN: Dict[int, Dict[str, Any]] = {
    20: dict(E=35.5, ZA=37, WH=5.5, MM=10, RT="M5", TG=22, BG=19.5, EE="M5", PL=6,
             KF="M6", AF=14, KK="M8", A=16),
    25: dict(E=39.5, ZA=39, WH=5.5, MM=10, RT="M5", TG=26, BG=19.5, EE="M5", PL=6,
             KF="M6", AF=14, KK="M8", A=16),
    32: dict(E=47, ZA=44, WH=6, MM=12, RT="M6", TG=32.5, BG=26, EE="G1/8", PL=6,
             KF="M8", AF=16, KK="M10x1.25", A=19),
    40: dict(E=54.5, ZA=45, WH=6.1, MM=12, RT="M6", TG=38, BG=26, EE="G1/8", PL=6,
             KF="M8", AF=16, KK="M10x1.25", A=19),
    50: dict(E=65.5, ZA=45, WH=7.7, MM=16, RT="M8", TG=46.5, BG=27, EE="G1/8", PL=8.2,
             KF="M10", AF=20, KK="M12x1.25", A=22),
    63: dict(E=75.5, ZA=49, WH=7.5, MM=16, RT="M8", TG=56.5, BG=27, EE="G1/8", PL=8.2,
             KF="M10", AF=20, KK="M12x1.25", A=22),
    80: dict(E=95.5, ZA=54, WH=8.9, MM=20, RT="M10", TG=72, BG=17, EE="G1/8", PL=10.5,
             KF="M12", AF=20, KK="M16x1.5", A=28),
    100: dict(E=113.5, ZA=67, WH=9, MM=20, RT="M10", TG=89, BG=21.5, EE="G1/8", PL=10.5,
              KF="M12", AF=20, KK="M16x1.5", A=28),
}  # fmt: skip

# SMC CJ2 basic (B): A rod end to nose face, B rod-nut A/F (=body flats),
# C barrel OD, D rod, F nose thread length, H rod end to body, MM rod
# thread, ND nose spigot (h8), NN nose thread, S body length, Z overall.
CJ2: Dict[int, Dict[str, Any]] = {
    6: dict(A=15, B=12, C=14, D=3, F=8, H=28, MM="M3", ND=6, NN="M6", S=51.5, Z=79.5),
    10: dict(A=15, B=12, C=14, D=4, F=8, H=28, MM="M4", ND=8, NN="M8x1", S=46, Z=74),
    16: dict(A=15, B=18.3, C=20, D=5, F=8, H=28, MM="M5", ND=10, NN="M10x1", S=47, Z=75),
}  # fmt: skip

# --------------------------------------------------------------------------- #
# Push-in fittings (SMC KQ2 tables, sealant R thread)
# --------------------------------------------------------------------------- #
# KQ2H male connector: (tube OD, R size) -> H hex A/F, D body, L overall,
# A height above the port face installed, M tube insertion depth, min port.
KQ2H: Dict[tuple, Dict[str, float]] = {
    (4, "1/8"): dict(H=10, D=7.7, L=14.3, A=11.2, M=13.3, port=3),
    (4, "1/4"): dict(H=14, D=7.7, L=16.7, A=12, M=13.3, port=3),
    (6, "1/8"): dict(H=10, D=9.7, L=18.4, A=15.3, M=13.3, port=4.5),
    (6, "1/4"): dict(H=14, D=9.7, L=16.7, A=12, M=13.3, port=4.5),
    (6, "3/8"): dict(H=17, D=9.7, L=18.1, A=13, M=13.3, port=4.5),
    (8, "1/8"): dict(H=14, D=13, L=22.5, A=19.4, M=14.2, port=6),
    (8, "1/4"): dict(H=14, D=13, L=22, A=17.3, M=14.2, port=6),
    (8, "3/8"): dict(H=17, D=13, L=18.1, A=13, M=14.2, port=6),
    (10, "1/8"): dict(H=17, D=15.6, L=23.8, A=20.7, M=15.6, port=6),
    (10, "1/4"): dict(H=17, D=15.6, L=27.3, A=22.6, M=15.6, port=7.5),
    (10, "3/8"): dict(H=17, D=15.6, L=23.5, A=18.4, M=15.6, port=7.5),
    (10, "1/2"): dict(H=22, D=15.6, L=22.3, A=15.9, M=15.6, port=7.5),
    (12, "1/4"): dict(H=19, D=18.2, L=28.7, A=24, M=17, port=9),
    (12, "3/8"): dict(H=19, D=18.2, L=25.9, A=20.8, M=17, port=9),
    (12, "1/2"): dict(H=22, D=18.2, L=22.3, A=15.9, M=17, port=9),
}  # fmt: skip

# KQ2L male elbow: H, D1 tube-side body, D2 thread-side body, L1 thread
# axis to tube-port face, L2 port face to tube axis, A installed height, M.
KQ2L: Dict[tuple, Dict[str, float]] = {
    (4, "1/8"): dict(H=10, D1=8.2, D2=10, L1=14.8, L2=16.2, A=17.2, M=13.3, port=3),
    (4, "1/4"): dict(H=14, D1=8.2, D2=10, L1=14.8, L2=21.7, A=21.1, M=13.3, port=3),
    (6, "1/8"): dict(H=10, D1=10.4, D2=10, L1=15.5, L2=17.3, A=19.4, M=13.3, port=4.5),
    (6, "1/4"): dict(H=14, D1=10.4, D2=10, L1=15.5, L2=22.8, A=23.3, M=13.3, port=4.5),
    (6, "3/8"): dict(H=17, D1=10.4, D2=10, L1=15.5, L2=24.1, A=24.2, M=13.3, port=4.5),
    (8, "1/8"): dict(H=10, D1=13.2, D2=10, L1=16.4, L2=18.7, A=22.2, M=14.2, port=4.5),
    (8, "1/4"): dict(H=14, D1=13.2, D2=12, L1=17.2, L2=25.4, A=27.3, M=14.2, port=6),
    (8, "3/8"): dict(H=17, D1=13.2, D2=12, L1=17.2, L2=25.5, A=27.0, M=14.2, port=6),
    (10, "1/8"): dict(H=12, D1=15.9, D2=12, L1=18.6, L2=23.6, A=28.4, M=15.6, port=6),
    (10, "1/4"): dict(H=17, D1=15.9, D2=17, L1=19.3, L2=28.7, A=31.9, M=15.6, port=7.5),
    (10, "3/8"): dict(H=17, D1=15.9, D2=17, L1=19.3, L2=29.6, A=32.4, M=15.6, port=7.5),
    (10, "1/2"): dict(H=22, D1=15.9, D2=17, L1=19.3, L2=33.6, A=35.1, M=15.6, port=7.5),
    (12, "1/4"): dict(H=17, D1=18.5, D2=17, L1=21.5, L2=30.0, A=34.5, M=17, port=9),
    (12, "3/8"): dict(H=17, D1=18.5, D2=17, L1=21.5, L2=30.9, A=35.0, M=17, port=9),
    (12, "1/2"): dict(H=22, D1=18.5, D2=17, L1=21.5, L2=34.9, A=37.7, M=17, port=9),
}  # fmt: skip

# KQ2T union tee: D body, L1 centre to run-port face, L2 centre to branch
# port face, M insertion depth, Q, O / N mounting hole, port.
KQ2T: Dict[int, Dict[str, float]] = {
    4: dict(D=8.2, L1=15.3, L2=19.4, M=13.3, Q=5.7, O=6, N=3.2, port=3),
    6: dict(D=10.4, L1=16.3, L2=21.5, M=13.3, Q=6.8, O=6, N=3.2, port=4.5),
    8: dict(D=13.2, L1=18.2, L2=24.8, M=14.2, Q=8.4, O=8, N=4.2, port=6),
    10: dict(D=15.9, L1=20.6, L2=28.6, M=15.6, Q=9.6, O=8, N=4.2, port=7.5),
    12: dict(D=18.5, L1=23, L2=32.3, M=17, Q=10.7, O=8, N=4.2, port=9),
}  # fmt: skip

# KQ2E bulkhead union: T body thread, H nut A/F, L overall, mounting hole,
# M, max panel thickness, port.
KQ2E: Dict[int, Dict[str, Any]] = {
    4: dict(T="M12x1", H=14, L=27.3, hole=13, M=13.3, panel=11, port=3),
    6: dict(T="M14x1", H=17, L=27.3, hole=15, M=13.3, panel=11, port=4.5),
    8: dict(T="M16x1", H=19, L=29.1, hole=17, M=14.2, panel=11, port=6),
    10: dict(T="M20x1", H=24, L=31.9, hole=21, M=15.6, panel=11, port=7.5),
    12: dict(T="M22x1", H=27, L=34.7, hole=23, M=17, panel=11, port=9),
}  # fmt: skip

# --------------------------------------------------------------------------- #
# Tubing
# --------------------------------------------------------------------------- #
# (material, OD) -> ID, min bending radius (mm), vendor model.
TUBING: Dict[tuple, Dict[str, Any]] = {
    ("PU", 4): dict(ID=2.5, min_bend=10, model="TU0425"),
    ("PU", 6): dict(ID=4.0, min_bend=15, model="TU0604"),
    ("PU", 8): dict(ID=5.0, min_bend=20, model="TU0805"),
    ("PU", 10): dict(ID=6.5, min_bend=27, model="TU1065"),
    ("PU", 12): dict(ID=8.0, min_bend=35, model="TU1208"),
    ("PA", 4): dict(ID=2.5, min_bend=13, model="T0425"),
    ("PA", 6): dict(ID=4.0, min_bend=24, model="T0604"),
    ("PA", 8): dict(ID=6.0, min_bend=48, model="T0806"),
    ("PA", 10): dict(ID=7.5, min_bend=60, model="T1075"),
    ("PA", 12): dict(ID=9.0, min_bend=75, model="T1209"),
}  # fmt: skip
TUBE_ODS = (4, 6, 8, 10, 12)

# --------------------------------------------------------------------------- #
# ISO 5599-1 valve interface sizes 1-3 (1989 Table 1)
# --------------------------------------------------------------------------- #
# L1 min half-length, LT interface length, W min width, X, Y min station
# pitch, T bolt, orifice area mm2; port = sub-base side port thread.
ISO5599: Dict[int, Dict[str, Any]] = {
    1: dict(L1=32.5, LT=65, W=38, X=16.5, Y=43, T="M5", area=79, port="G1/4"),
    2: dict(L1=40.5, LT=81, W=50, X=22, Y=56, T="M6", area=143, port="G3/8"),
    3: dict(L1=53, LT=106, W=64, X=29, Y=71, T="M8", area=269, port="G1/2"),
}  # fmt: skip

# --------------------------------------------------------------------------- #
# Modular FRL (SMC AC series)
# --------------------------------------------------------------------------- #
# P1 ports, P2 gauge port, A overall (F.R.L.), B below port axis, C above
# port axis, F module width, G maintenance clearance, J gauge axis offset,
# mass kg (F.R.L. unit).
AC_FRL: Dict[str, Dict[str, Any]] = {
    "AC20": dict(P1=("1/8", "1/4"), P2="1/8", A=126, B=123, C=36, F=41.5, G=60, J=28.5, mass=0.73),
    "AC30": dict(P1=("1/4", "3/8"), P2="1/8", A=167, B=153, C=38, F=55, G=80, J=29.5, mass=1.00),
    "AC40": dict(P1=("1/4", "3/8", "1/2"), P2="1/4", A=220, B=187, C=40, F=72.5, G=110, J=34, mass=1.74),
}  # fmt: skip


# SMC CJ2 expressed in the round-cylinder (DSNU) columns. From the CJ2 table:
# B -> nose spigot ND, BE -> NN, BF -> F, D / D4 -> C (rolled stainless
# tube, caps of the same OD), MM -> D, KK -> MM, L2 -> S + F, WF -> H - F,
# ZJ -> Z, EE M5. Estimated: rod thread length AM = min(A, WF - 3), port
# centre PL = 5 (GB), mounting nut A/F KV = B and height KW = NN / 2; no
# rear eye on the basic (B) style.
def _cj2_round(b: int) -> Dict[str, Any]:
    c = CJ2[b]
    wf = c["H"] - c["F"]
    nn = c["NN"]
    nn_d = float(nn[1:].split("x")[0])
    return dict(AM=min(c["A"], wf - 3), B=c["ND"], BE=nn, BF=c["F"], CD=None, D=c["C"], D4=c["C"],
                EE="M5", EW=None, KK=c["MM"], KV=c["B"], KW=round(nn_d / 2, 1), MM=c["D"], L=None,
                L2=c["S"] + c["F"], PL=5, WF=wf, XC=None, ZJ=c["Z"], SW=None)  # fmt: skip


CJ2_ROUND: Dict[int, Dict[str, Any]] = {b: _cj2_round(b) for b in CJ2}
ROUND_SERIES: Dict[str, Dict[int, Dict[str, Any]]] = {
    "ISO 6432": DSNU,
    "SMC CJ2": CJ2_ROUND,
}
