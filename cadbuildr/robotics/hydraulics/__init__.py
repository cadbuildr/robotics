"""cadbuildr-hydraulics: fluid-power ports, tube fittings, tube, hose,
cylinders, ISO 4401 valve interfaces and manifolds, power-unit pieces.

* :mod:`.ports`: SAE J1926-1 / ISO 11926-1 ORB, ISO 6149-1, ISO 1179-1 BSPP
  and NPTF ports cut into any part (spot face, O-ring counterbore,
  cosmetic thread); O-rings.
* :mod:`.fittings`: ISO 8434-1 24 degree cone (DIN 2353) L / S series,
  ISO 8434-3 / SAE J1453 ORFS, SAE J514 JIC 37 degree: bodies (straight,
  stud, elbow, tee, bulkhead), nuts, cutting rings, sleeves, made-up
  fittings.
* :mod:`.lines`: EN 10305-4 tube (straight / bent along a route) rated by
  the Barlow formula (DIN 2413); EN 853 / EN 857 / SAE J517 hoses, crimp
  stems and hose assemblies routed with lines and arcs.
* :mod:`.cylinders`: ISO 6020-2 compact tie-rod cylinders (bores 25-200,
  MP1 / MP3 / ME5 / MS2) and an ISO 6022 mill-type envelope; rods on a
  slider joint; force and buckling checks.
* :mod:`.valves`: ISO 4401 sizes 03 / 05 / 07 / 08 mounting surfaces,
  subplates, multi-station manifolds with drilled galleries, solenoid
  valve keep-outs.
* :mod:`.power`: reservoir, SAE J744 gear pump, IEC B5 motor, bell
  housing, coupling, suction strainer, return filter.
* :mod:`.calc`: Barlow rating, flow velocity, cylinder force, buckling.
* :mod:`.demos`: a power unit driving an ISO 6020-2 cylinder.

Everything that mates carries a typed interface (:mod:`.interfaces`):
``HydraulicPort`` / ``StudEnd`` (port type + thread checked),
``FittingEnd`` (system + size + gender), ``TubeSocket`` / ``TubeEnd``,
``HoseSocket`` / ``HoseEnd``, ``ValveFace`` / ``ValveSeat``, ``PumpFlange``
/ ``PumpMount``, ``MotorFlange`` / ``MotorMount``, ``CylinderMount``,
``PistonRodEnd``, ``FootPlate`` / ``FootSeat``.
"""

from . import interfaces  # noqa: F401  (registers the mate rules)
from .calc import (
    BUCKLING_CASES,
    buckling_check,
    cylinder_force,
    flow_velocity,
    pressure_issue,
    tube_rating,
    velocity_issue,
)
from .cylinders import (
    CylinderBarrel,
    CylinderCap,
    CylinderHead,
    ISO6020Cylinder,
    ISO6022BodyEnvelope,
    ISO6022CylinderEnvelope,
    ME5Flange,
    PistonRod,
    TieRod,
    TieRodNut,
    iso6020_layout,
)
from .demos import HydraulicPowerUnit, manhattan_route, world_pose
from .errors import (
    BendRadiusError,
    BucklingError,
    HydraulicsError,
    PortMismatch,
    PressureRatingError,
    RoutingError,
    StrokeError,
    TubeSizeMismatch,
    UnknownSize,
)
from .fittings import (
    BulkheadLockNut,
    CuttingRing,
    JICSleeve,
    ORFSSleeve,
    TubeFitting,
    TubeFittingBody,
    TubeNut,
    end_dims,
    fitting_sizes,
    stud_for,
)
from .interfaces import (
    CylinderMount,
    FittingEnd,
    FootPlate,
    FootSeat,
    HoseEnd,
    HoseSocket,
    HydraulicPort,
    MotorFlange,
    MotorMount,
    PistonRodEnd,
    PumpFlange,
    PumpMount,
    StudEnd,
    TubeEnd,
    TubeSocket,
    ValveFace,
    ValveSeat,
    check_port,
    end_mismatch,
    port_mismatch,
)
from .lines import (
    BentTube,
    Hose,
    HoseAssembly,
    HoseFitting,
    HoseStem,
    HydraulicTube,
    hose_spec,
    plan_route,
    tube_spec,
)
from .ports import (
    PORT_TYPES,
    ORing,
    PortBlock,
    PortSpec,
    cut_port,
    port_sizes,
    port_spec,
)
from .power import (
    BellHousing,
    CouplingEnvelope,
    ElectricMotorEnvelope,
    GearPumpEnvelope,
    ReservoirTank,
    ReturnFilterEnvelope,
    SuctionStrainerEnvelope,
    pump_flow,
)
from .threads import CosmeticThread, ThreadSpec, check_thread_pair, thread_spec
from .valves import (
    ManifoldBlock,
    SolenoidValveEnvelope,
    Subplate,
    cut_iso4401_seat,
    iso4401,
)

LIBRARY_ID = "robotics.hydraulics"
LIBRARY_NAME = "Hydraulics"
LIBRARY_TAB = "Hydraulics"

TOOLBAR = {
    "tab": LIBRARY_TAB,
    "sections": [
        {"id": "ports", "label": "Ports & seals", "items": ["PortBlock", "ORing"]},
        {
            "id": "fittings",
            "label": "Tube fittings",
            "items": [
                "TubeFitting",
                "TubeFittingBody",
                "TubeNut",
                "CuttingRing",
                "ORFSSleeve",
                "JICSleeve",
                "BulkheadLockNut",
            ],
        },
        {"id": "tube", "label": "Tube", "items": ["HydraulicTube", "BentTube"]},
        {
            "id": "hose",
            "label": "Hose",
            "items": ["HoseAssembly", "HoseFitting", "HoseStem", "Hose"],
        },
        {
            "id": "cylinders",
            "label": "Cylinders",
            "items": ["ISO6020Cylinder", "ISO6022CylinderEnvelope"],
        },
        {
            "id": "cylinder_parts",
            "label": "Cylinder parts",
            "items": [
                "CylinderCap",
                "CylinderHead",
                "CylinderBarrel",
                "ME5Flange",
                "TieRod",
                "TieRodNut",
                "PistonRod",
                "ISO6022BodyEnvelope",
            ],
        },
        {
            "id": "valves",
            "label": "Valves & manifolds",
            "items": ["ManifoldBlock", "Subplate", "SolenoidValveEnvelope"],
        },
        {
            "id": "power_unit",
            "label": "Power unit",
            "items": [
                "ReservoirTank",
                "GearPumpEnvelope",
                "ElectricMotorEnvelope",
                "BellHousing",
                "CouplingEnvelope",
                "SuctionStrainerEnvelope",
                "ReturnFilterEnvelope",
            ],
        },
        {"id": "demos", "label": "Demos", "items": ["HydraulicPowerUnit"]},
    ],
}

__all__ = [
    "BUCKLING_CASES", "BellHousing", "BendRadiusError", "BentTube", "BucklingError",
    "BulkheadLockNut", "CosmeticThread", "CouplingEnvelope", "CuttingRing", "CylinderBarrel",
    "CylinderCap", "CylinderHead", "CylinderMount", "ElectricMotorEnvelope", "FittingEnd",
    "FootPlate", "FootSeat", "GearPumpEnvelope", "Hose", "HoseAssembly", "HoseEnd",
    "HoseFitting", "HoseSocket", "HoseStem", "HydraulicPort", "HydraulicPowerUnit",
    "HydraulicTube", "HydraulicsError", "ISO6020Cylinder", "ISO6022BodyEnvelope",
    "ISO6022CylinderEnvelope", "JICSleeve", "ME5Flange", "ManifoldBlock", "MotorFlange",
    "MotorMount", "ORFSSleeve", "ORing", "PORT_TYPES", "PistonRod", "PistonRodEnd",
    "PortBlock", "PortMismatch", "PortSpec", "PressureRatingError", "PumpFlange", "PumpMount",
    "ReservoirTank", "ReturnFilterEnvelope", "RoutingError", "SolenoidValveEnvelope",
    "StrokeError", "StudEnd", "Subplate", "SuctionStrainerEnvelope", "ThreadSpec", "TieRod",
    "TieRodNut", "TubeEnd", "TubeFitting", "TubeFittingBody", "TubeNut", "TubeSizeMismatch",
    "TubeSocket", "UnknownSize", "ValveFace", "ValveSeat", "buckling_check", "check_port",
    "check_thread_pair", "cut_iso4401_seat", "cut_port", "cylinder_force", "end_dims",
    "end_mismatch", "fitting_sizes", "flow_velocity", "hose_spec", "iso4401",
    "iso6020_layout", "manhattan_route", "plan_route", "port_mismatch", "port_sizes",
    "port_spec", "pressure_issue", "pump_flow", "stud_for", "thread_spec", "tube_rating",
    "tube_spec", "velocity_issue", "world_pose",
]  # fmt: skip
