"""cadbuildr.robotics — hobby / education robot building blocks.

Servos (SG90, MG90S, MG996R, DS3218, Feetech STS3215) with horn, ear-screw
and revolute-output interfaces; horns; brackets (mount plate, cradle, horn
L-bracket, U-bracket); gear motors (TT, N20) + brackets + wheels (also omni,
mecanum) and ball casters; hole-grid chassis plates; servo links and leg
modules; sensors (HC-SR04, cameras) and their mounts; RC radio gear
(FrSky Archer receivers, 4.8 V NiMH AAA receiver packs); and posable
assemblies: :class:`PanTilt`, :class:`Leg2DoF`, :class:`Leg3DoF`,
:class:`RobotCar`.

Every catalog item is a ``cadbuildr.foundation.library`` configurable (it
shows in the library browser with widgets), and parts join with
``assembly.connect`` through the interfaces in :mod:`.interfaces`. Servo
chains are built with :mod:`.kinematics` (``mount_servo`` / ``drive`` /
``attach``), and every actuated joint is a servo angle you can pose.
"""

from . import interfaces  # noqa: E402,F401  (registers the mate rules)
from .actuator import (  # noqa: E402
    ActuatorMount,
    ActuatorOutput,
    ActuatorSpec,
    BoltCircle,
    FlangePlate,
    MountSeat,
    OutputSeat,
    actuator_spec,
    add_actuator_anchors,
    is_actuator,
)
from .brackets import HornBracket, ServoBracket, ServoMountPlate, UBracket  # noqa: E402
from .chassis import ChassisPlate, RobotCar, SiteError, mount_board  # noqa: E402
from .grippers import ClawGripper, ClawJaw, ClawPalm  # noqa: E402
from .horns import FEETECH_HORNS, FeetechHorn, HORN_STYLES, ServoHorn  # noqa: E402
from .kinematics import (  # noqa: E402
    Posable,
    ServoJoint,
    ServoTravelError,
    attach,
    drive,
    mount_servo,
    screw_ears,
)
from .legs import (  # noqa: E402
    CurvedFootLink,
    FemurLink,
    Leg2DoF,
    Leg3DoF,
    LegChain,
    ServoLink,
    default_link_length,
    min_link_length,
    servo_leg,
    servo_leg3,
)
from .brushless import BRUSHLESS, BrushlessMotor, brushless_spec  # noqa: E402
from .drones import (  # noqa: E402
    FRAME_CLASSES,
    FREESTYLE_FRAMES,
    STACKS,
    FreestyleFrame,
    QuadFrame,
    add_frame,
    frame_spec,
)
from .fpv_quad import QUAD_BUILDS, FPVQuad, quad_build  # noqa: E402
from .motors import (  # noqa: E402
    GEARMOTORS_37D,
    MOTORS,
    Gearmotor37D,
    OUTRUNNERS,
    MotorMountBracket,
    N20Motor,
    OutrunnerMotor,
    TTMotor,
    UnknownMotorValue,
    outrunner_spec,
    pattern_holes,
)
from .pantilt import PanTilt  # noqa: E402
from .posing import (  # noqa: E402
    Gait,
    apply_leg_poses,
    creep,
    floor_anchor,
    ground_on_toes,
    leg_joints,
    tripod,
    trot,
    wave,
)
from .rc import RC_RECEIVERS, RECEIVER_PACKS, RCReceiver, ReceiverPack  # noqa: E402
from .robots import Hexapod, HexapodBody, Quadruped, QuadrupedBody  # noqa: E402
from .sensors import CAMERAS, CameraModule, HCSR04, SensorMountBracket  # noqa: E402
from .servos import (
    BUS_SERVOS,
    SERVOS,
    SPLINES,
    BusServo,
    HobbyServo,
    servo_spec,
)  # noqa: E402
from .servo_frame import (  # noqa: E402
    STS3215,
    STS3215_VARIANTS,
    XL330_VARIANTS,
    DynamixelX330,
    ServoEnvelope,
    ServoVariant,
)
from .wheels import (
    ROLLER_WHEELS,
    RollerError,
    roller_radius,
    CASTER_BALLS,
    WHEELS,
    CasterBall,
    MecanumWheel,
    OmniWheel,
    Wheel,
)  # noqa: E402

LIBRARY_ID = "robotics"
LIBRARY_NAME = "Robotics building blocks"
LIBRARY_TAB = "Robotics"

# Ribbon layout: finished mechanisms first, then the parts they are made of.
TOOLBAR = {
    "tab": LIBRARY_TAB,
    "sections": [
        {
            "id": "robots",
            "label": "Robots",
            "items": [
                "PanTilt",
                "RobotCar",
                "Quadruped",
                "Hexapod",
                "Leg2DoF",
                "Leg3DoF",
                "ClawGripper",
            ],
        },
        {
            "id": "servos",
            "label": "Servos",
            "items": [
                "HobbyServo",
                "BusServo",
                "STS3215",
                "DynamixelX330",
                "ServoHorn",
                "FeetechHorn",
            ],
        },
        {
            "id": "brackets",
            "label": "Brackets",
            "items": [
                "ServoMountPlate",
                "ServoBracket",
                "HornBracket",
                "UBracket",
                "FlangePlate",
            ],
        },
        {
            "id": "links",
            "label": "Links",
            "items": [
                "ServoLink",
                "FemurLink",
                "CurvedFootLink",
                "ClawPalm",
                "ClawJaw",
            ],
        },
        {
            "id": "drive",
            "label": "Drive",
            "items": [
                "TTMotor",
                "N20Motor",
                "Gearmotor37D",
                "MotorMountBracket",
                "Wheel",
                "OmniWheel",
                "MecanumWheel",
                "CasterBall",
            ],
        },
        {
            "id": "rc",
            "label": "RC radio",
            "items": ["RCReceiver", "ReceiverPack"],
        },
        {
            "id": "drones",
            "label": "Drones",
            "items": [
                "FPVQuad",
                "FreestyleFrame",
                "BrushlessMotor",
                "QuadFrame",
                "OutrunnerMotor",
            ],
        },
        {
            "id": "drone_frame",
            "label": "Drone frame parts",
            "items": [
                "FramePlate",
                "FrameArm",
                "RoundStandoff",
                "CameraSidePlate",
                "BatteryPad",
                "BatteryStrap",
                "AntennaMount",
            ],
        },
        {
            "id": "chassis",
            "label": "Chassis",
            "items": ["ChassisPlate", "QuadrupedBody", "HexapodBody"],
        },
        {
            "id": "sensors",
            "label": "Sensors",
            "items": ["HCSR04", "CameraModule", "SensorMountBracket"],
        },
    ],
}

__all__ = [
    "ActuatorMount",
    "ActuatorOutput",
    "ActuatorSpec",
    "BoltCircle",
    "FlangePlate",
    "MountSeat",
    "OutputSeat",
    "actuator_spec",
    "add_actuator_anchors",
    "is_actuator",
    "RC_RECEIVERS",
    "RECEIVER_PACKS",
    "RCReceiver",
    "ReceiverPack",
    "BRUSHLESS",
    "BUS_SERVOS",
    "BrushlessMotor",
    "FPVQuad",
    "FREESTYLE_FRAMES",
    "FreestyleFrame",
    "QUAD_BUILDS",
    "add_frame",
    "brushless_spec",
    "frame_spec",
    "quad_build",
    "BusServo",
    "CAMERAS",
    "CASTER_BALLS",
    "CameraModule",
    "CasterBall",
    "ChassisPlate",
    "ClawGripper",
    "ClawJaw",
    "ClawPalm",
    "CurvedFootLink",
    "FemurLink",
    "HCSR04",
    "FEETECH_HORNS",
    "FeetechHorn",
    "HORN_STYLES",
    "HobbyServo",
    "HornBracket",
    "Leg2DoF",
    "Leg3DoF",
    "LegChain",
    "MOTORS",
    "OUTRUNNERS",
    "OutrunnerMotor",
    "QuadFrame",
    "FRAME_CLASSES",
    "STACKS",
    "UnknownMotorValue",
    "outrunner_spec",
    "pattern_holes",
    "MecanumWheel",
    "MotorMountBracket",
    "N20Motor",
    "GEARMOTORS_37D",
    "Gearmotor37D",
    "OmniWheel",
    "PanTilt",
    "Posable",
    "RobotCar",
    "SERVOS",
    "SPLINES",
    "SensorMountBracket",
    "ServoBracket",
    "ServoHorn",
    "ServoJoint",
    "ServoLink",
    "ServoMountPlate",
    "ServoTravelError",
    "SiteError",
    "TTMotor",
    "UBracket",
    "WHEELS",
    "ROLLER_WHEELS",
    "RollerError",
    "roller_radius",
    "Wheel",
    "attach",
    "drive",
    "default_link_length",
    "min_link_length",
    "mount_board",
    "mount_servo",
    "screw_ears",
    "servo_leg",
    "servo_leg3",
    "servo_spec",
    "STS3215",
    "STS3215_VARIANTS",
    "XL330_VARIANTS",
    "DynamixelX330",
    "ServoEnvelope",
    "ServoVariant",
    "Gait",
    "Hexapod",
    "HexapodBody",
    "Quadruped",
    "QuadrupedBody",
    "apply_leg_poses",
    "creep",
    "floor_anchor",
    "ground_on_toes",
    "leg_joints",
    "tripod",
    "trot",
    "wave",
]
