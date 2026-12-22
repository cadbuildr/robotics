"""Mechanisms: kinematic building blocks on foundation joints and relations.

Linkages (four-bar with Grashof classification, slider-crank), disc cams
from motion laws, Geneva drives, gear trains (planetary, simple) from stdlib
gears / bearings / shafts, rack & pinion and lead screw stages, flexures.
Every assembly is a connect sequence with a pose input (``crank_angle``,
``cam_angle``, ``input_angle``...) and a ``set_pose`` method; gear and screw
couplings are foundation joint relations. :mod:`.kinematics` holds the pure
math (sizing, checks) for agents and tests.
"""

from . import interfaces  # noqa: F401  (registers the pivot / slide mate rules)
from .belts import BeltDrive, TimingBelt
from .cams import CamBase, CamFollower, CamFollowerRod, DiscCam, cam_program
from .flexures import MATERIALS, NotchHinge, ParallelFlexure
from .gear_trains import (
    CompoundGearTrain,
    PlanetaryCover,
    Worm,
    WormDrive,
    WormHousing,
    WormWheel,
    GearPlate,
    PlanetCarrier,
    PlanetaryGearbox,
    RingGear,
    SimpleGearTrain,
    internal_gear_cutter_outline,
)
from .geneva import GenevaBase, GenevaDrive, GenevaDriver, GenevaWheel
from .interfaces import PivotBottom, PivotTop, SlideShoe, SlideWay
from .kinematics import (
    CamError,
    CamProgram,
    GearTrainError,
    LinkageLockError,
    MechanismError,
    belt_center_distance,
    belt_length,
    compound_ratio,
    fourbar_input_range,
    fourbar_pose,
    geneva_geometry,
    geneva_wheel_angle,
    grashof,
    planetary_check,
    slider_crank_pose,
    worm_ratio,
)
from .linkages import FourBar, ScissorLift, ScotchYoke, SliderCrank, ToggleClamp
from .links import Link, SlideGuide, SliderBlock, Yoke
from .ratchet import Pawl, RatchetBase, RatchetPawl, RatchetWheel
from .suspension import SHOCK_SIZES, Coilover
from .stages import (
    LeadScrewStage,
    Rack,
    RackBase,
    RackPinionStage,
    ScrewCarriage,
    ScrewStageBase,
)

LIBRARY_ID = "robotics.mechanisms"
LIBRARY_NAME = "Mechanisms"
LIBRARY_TAB = "Mechanisms"

TOOLBAR = {
    "tab": "Mechanisms",
    "sections": [
        {
            "id": "linkages",
            "label": "Linkages",
            "items": [
                "FourBar",
                "SliderCrank",
                "ScotchYoke",
                "ToggleClamp",
                "ScissorLift",
                "Link",
                "SlideGuide",
                "SliderBlock",
                "Yoke",
            ],
        },
        {
            "id": "cams",
            "label": "Cams & indexing",
            "items": [
                "CamFollower",
                "DiscCam",
                "CamFollowerRod",
                "CamBase",
                "GenevaDrive",
                "GenevaWheel",
                "GenevaDriver",
                "GenevaBase",
                "RatchetPawl",
                "RatchetWheel",
                "Pawl",
                "RatchetBase",
            ],
        },
        {
            "id": "gear-trains",
            "label": "Gear trains",
            "items": [
                "PlanetaryGearbox",
                "SimpleGearTrain",
                "CompoundGearTrain",
                "WormDrive",
                "Worm",
                "WormWheel",
                "WormHousing",
                "WormWheel",
                "PlanetaryCover",
                "RingGear",
                "PlanetCarrier",
                "GearPlate",
            ],
        },
        {
            "id": "vehicles",
            "label": "Suspension",
            # wheels, cranks, pedals and vehicles are in cadbuildr-cycles
            "items": ["Coilover"],
        },
        {
            "id": "stages",
            "label": "Linear stages",
            "items": [
                "RackPinionStage",
                "LeadScrewStage",
                "Rack",
                "RackBase",
                "ScrewStageBase",
                "ScrewCarriage",
                "BeltDrive",
                "TimingBelt",
            ],
        },
        {
            "id": "flexures",
            "label": "Flexures",
            "items": ["NotchHinge", "ParallelFlexure"],
        },
    ],
}

__all__ = [
    "Coilover",
    "SHOCK_SIZES",
    "BeltDrive",
    "TimingBelt",
    "Pawl",
    "RatchetBase",
    "RatchetPawl",
    "RatchetWheel",
    "CompoundGearTrain",
    "PlanetaryCover",
    "Worm",
    "WormDrive",
    "WormHousing",
    "WormWheel",
    "MATERIALS",
    "CamBase",
    "CamError",
    "CamFollower",
    "CamFollowerRod",
    "CamProgram",
    "DiscCam",
    "FourBar",
    "GearPlate",
    "GearTrainError",
    "GenevaBase",
    "GenevaDrive",
    "GenevaDriver",
    "GenevaWheel",
    "LeadScrewStage",
    "Link",
    "LinkageLockError",
    "MechanismError",
    "NotchHinge",
    "ParallelFlexure",
    "PivotBottom",
    "PivotTop",
    "PlanetCarrier",
    "PlanetaryGearbox",
    "Rack",
    "RackBase",
    "RackPinionStage",
    "RingGear",
    "ScrewCarriage",
    "ScrewStageBase",
    "SimpleGearTrain",
    "SlideGuide",
    "SlideShoe",
    "SlideWay",
    "SliderBlock",
    "SliderCrank",
    "ScotchYoke",
    "ScissorLift",
    "ToggleClamp",
    "Yoke",
    "belt_center_distance",
    "belt_length",
    "cam_program",
    "compound_ratio",
    "fourbar_input_range",
    "fourbar_pose",
    "geneva_geometry",
    "geneva_wheel_angle",
    "grashof",
    "internal_gear_cutter_outline",
    "planetary_check",
    "slider_crank_pose",
    "worm_ratio",
]
