# cadbuildr-robotics

Things that **move or push**, on CADbuildr foundation. One library, four
sub-libraries, each with its own library id:

| Import | Library id | What |
|---|---|---|
| `cadbuildr.robotics.mechanisms` | `robotics.mechanisms` | linkages, cams, Geneva drives, gear trains, rack / screw stages, belts, ratchets, flexures, suspension |
| `cadbuildr.robotics` | `robotics` | hobby, bus and Dynamixel servos, horns, brackets, gear and brushless motors, wheels, chassis plates, legs, grippers, sensor mounts, RC radio |
| `cadbuildr.robotics.pneumatics` | `robotics.pneumatics` | ISO 15552 / 6432 / 21287 cylinders, mountings, rod ends, push-in fittings, tubing, ISO 5599-1 valves, FRL units |
| `cadbuildr.robotics.hydraulics` | `robotics.hydraulics` | SAE / ISO ports, 24° cone, ORFS and JIC fittings, tube and hose, ISO 6020-2 cylinders, ISO 4401 manifolds, power-unit pieces |

Every item is a `cadbuildr.foundation.library` configurable (typed inputs,
valid defaults), every assembly is placed with `ground` + `connect` on typed
interfaces, and every moving joint has a pose you set by value. Item ids are
`robotics:<Class>` or `robotics.<sub>:<Class>` (for example `robotics:STS3215`,
`robotics.mechanisms:FourBar`).

```bash
pip install cadbuildr-robotics
python -m cadbuildr.foundation.library manifest cadbuildr.robotics.mechanisms
```

`cadbuildr-robotics` 0.1.0 merges `cadbuildr-mechanisms`, `cadbuildr-robotics`,
`cadbuildr-pneumatics` and `cadbuildr-hydraulics`. The old imports
(`cadbuildr.mechanisms`, `cadbuildr.robotics`, `cadbuildr.pneumatics`,
`cadbuildr.hydraulics`) still work for one release and warn with a
`DeprecationWarning`.

## Mechanisms

Kinematic building blocks for CADbuildr: things that **move** — linkages,
cams, intermittent drives, gear trains, linear stages, flexures. Every item
is a `cadbuildr.foundation.library` configurable (`@part` / `@assembly`,
typed inputs, configurations), every assembly is a **connect sequence** on
interfaces (no coordinates) with a **pose input** (`crank_angle`,
`cam_angle`, `driver_angle`, `input_angle`, `pinion_angle`,
`screw_angle`) and a `set_pose(...)` method, and gear / screw couplings are
foundation **joint relations** (`GearRelation`, `RackPinionRelation`,
`ScrewRelation`). Closed kinematic loops are closed by `connect`, so a wrong
solution fails loudly and `assembly.check()` reports `loop` errors.

| Item | What | Pose input |
|---|---|---|
| `FourBar` | crank, coupler, rocker on a ground link; Grashof class, open / crossed branch, coupler point (Chebyshev preset) | `crank_angle` |
| `SliderCrank` | crank + rod + slider block on a `SlideGuide` | `crank_angle` |
| `ScotchYoke` | crank pin in a slotted `Yoke` (pure harmonic slide; pin-in-slot loop) | `crank_angle` |
| `CamFollower` | `DiscCam` (profile from a dwell-rise-dwell-return law: cycloidal, harmonic, 3-4-5, uniform) + roller / flat / knife follower | `cam_angle` |
| `GenevaDrive` | `GenevaWheel` + `GenevaDriver` (pin + locking disc) on a base | `driver_angle` |
| `PlanetaryGearbox` | stdlib `SpurGear` sun + planets, `RingGear`, `PlanetCarrier`, stdlib `DeepGrooveBearing` x2, stdlib `Shaft`, housing; tooth counts checked | `input_angle` |
| `SimpleGearTrain` | input / idler / output stdlib gears on shafts in bearings | `input_angle` |
| `RackPinionStage` | `Rack` on a slide way + stdlib pinion, shaft, bearing | `pinion_angle` |
| `LeadScrewStage` | stdlib `LeadScrewT8` in two bearings, `ScrewCarriage` + stdlib T8 nut | `screw_angle` |
| `ToggleClamp` | over-centre four-bar clamp: toggle angle, `over_center`, mechanical advantage | `handle_angle` |
| `ScissorLift` | N crossed-arm stages standing on a slide guide, platform on top; height = N x arm x sin(angle) | `lift_angle` |
| `CompoundGearTrain` | two-stage inline compound reduction (stdlib gears on 3 shafts, 2 layers); gear-to-shaft clearance checked | `input_angle` |
| `WormDrive` | `Worm` (ZA 20 deg axial thread) in two bearings + wheel on a vertical shaft in a `WormHousing`; lead angle, self-locking, efficiency | `worm_angle` |
| `BeltDrive` | two stdlib `GT2Pulley`s + `TimingBelt`; centre distance from the belt tooth count | `driver_angle` |
| `RatchetPawl` | sawtooth `RatchetWheel` + `Pawl` solved onto the teeth | `wheel_angle` |
| `Coilover` | metric rear shock (190x45 / 210x50 / 230x60): damper body, shaft, perch + collar, stdlib `CompressionSpring` at the installed length; rate / force reported | `travel` |
| `BalanceBike` | kids' balance bike: frame tubes, rigid `Fork` in a `Headset`, two `BikeWheel`s (ISO 5775, stdlib 608 hub bearings), saddle, bar | `steer` |
| `CrankAndPedal`, `BikeTrailer` | `CrankArm` + `PlatformPedal` (9/16-20 or 1/2-20); two-wheel cargo trailer chassis with drawbar | — |
| `NotchHinge`, `ParallelFlexure` | monolithic flexures with stiffness / safe stroke per material | — |

`PlanetaryGearbox(cover=True)` closes the box: taller ring, `PlanetaryCover` with a 6801 output bearing on the carrier boss, DIN 912 M3 screws on a bolt circle (one connected, the rest by `polar_pattern`). `FourBar.coupler_curve(n)` samples the coupler point; the "Watt straight-line" configuration and `watt_linkage(rocker, coupler)` give a Watt linkage.

Parts: `Link`, `SlideGuide`, `SliderBlock`, `Yoke`, `DiscCam`, `CamFollowerRod`,
`CamBase`, `GenevaWheel`, `GenevaDriver`, `GenevaBase`, `RingGear`,
`PlanetCarrier`, `GearPlate`, `Rack`, `RackBase`, `ScrewStageBase`,
`ScrewCarriage`, `PlanetaryCover`, `Worm`, `WormHousing`, `TimingBelt`, `RatchetWheel`, `Pawl`, `RatchetBase`. Interfaces (`cadbuildr.robotics.mechanisms.interfaces`):
`PivotTop` / `PivotBottom` (revolute pin joint, links stack layer on layer)
and `SlideWay` / `SlideShoe` (slider).

`cadbuildr.robotics.mechanisms.kinematics` is the pure math, usable without CAD:
`grashof`, `fourbar_pose`, `fourbar_input_range`, `transmission_angle`,
`slider_crank_pose`, `CamProgram`, `cam_profile_points`,
`cam_pressure_angle`, `geneva_geometry`, `geneva_wheel_angle`,
`planetary_check`, `compound_ratio`, `worm_ratio`, `belt_length`,
`belt_center_distance`, `lead_travel`, `rack_travel`,
`notch_hinge_stiffness`, `parallel_flexure_stiffness`,
`scissor_lift_height`, `fourbar_coupler_curve`, `fourbar_velocity_ratio`, `watt_linkage`, `worm_geometry`, `compound_layout_check`, `ratchet_pawl_angle`.

#### Known simplifications

- Curved outlines (cam profiles, Geneva slots / locking arcs, link ends) are dense polylines of exact points, not true arcs / splines.
- Worm wheel: throated, helical at the worm lead angle (twisted sweep of the involute section + toroidal throat cut), but its teeth are straight-sided in the normal section rather than hobbed (a true enveloping hob cut needs a kernel boolean of the worm swept along its own motion), and they are not phased to the worm thread.
- GT2 belt: real pitch / thickness / tooth height / PLD; tooth tip radius and base width are estimated (published flank R1.0 and root R0.15 not modelled). The belt is rigid: it stays put while the pulleys turn (teeth re-align every pulley tooth pitch). The stdlib GT2Pulley draws its body at the pitch radius, so the belt land (0.254 inside the pitch line) touches it (a real pulley OD is PD - 2 PLD).
- Lead screw: travel per turn is the screw's own `lead` (`getattr(screw, "lead", screw.pitch)`), so it follows stdlib's Tr8x8 4-start screw once merged; with today's release stdlib the drawn thread and the lead are ISO P2 single start (2 mm per turn).
- Link pins are holes only (no shoulder screws / dowels + circlips yet); planets ride their pins without needle bearings; gears have no axial retention (collars / circlips).
- Rack duplicates stdlib's straight 20 deg rack (no root fillet); the cam roller is fused to the follower rod; the pawl has no spring.

Vehicle examples (runnable): `examples/kid_balance_bike.py`, `examples/coilover_two_poses.py`,
`examples/platform_pedal.py`, `examples/bike_trailer_chassis.py`.

```python
from cadbuildr.foundation import show
from cadbuildr.robotics.mechanisms import FourBar, PlanetaryGearbox, planetary_check

print(planetary_check(15, 12, 3))         # ok, ratio 3.6
fb = FourBar(ground=100, crank=30, coupler=90, rocker=70, crank_angle=45)
print(fb.grashof.kind)                    # crank-rocker
fb.set_pose(120)                          # re-solve, move the links
show(PlanetaryGearbox(input_angle=90))
```

```bash
python -m cadbuildr.foundation.library manifest cadbuildr.robotics.mechanisms
echo '{"item": "robotics.mechanisms:GenevaDrive", "inputs": {"slots": 4}}' | python -m cadbuildr.foundation.library eval
```

## Robotics

Hobby and education robot building blocks for CADbuildr: the servos, horns,
brackets, gear motors, wheels, chassis plates, links, legs and sensor mounts
that maker robots are built from — modelled from published dimensions, and
wired together through typed interfaces so an assembly is a sequence of
`connect` calls and every actuated joint is a servo angle you can pose.

| Group | Items |
|---|---|
| Servos | `HobbyServo` (SG90, MG90S, MG996R, DS3218), `BusServo` (Feetech STS3215), `ServoHorn` (single / double / cross / disc, 21T / 25T) |
| Brackets | `ServoMountPlate` (flat or on legs), `ServoBracket` (multi-function cradle), `HornBracket` (L, plain or HC-SR04), `UBracket` |
| Drive | `TTMotor`, `N20Motor`, `Gearmotor37D` (Pololu 37D, datasheet torque/speed/mass), `MotorMountBracket`, `Wheel`, `OmniWheel`, `MecanumWheel`, `CasterBall` |
| Drones | `OutrunnerMotor` (`OUTRUNNERS` 0802-2807), `QuadFrame` (2-7 in classes, `FRAME_CLASSES`, `STACKS`); real parts: `BrushlessMotor` (`BRUSHLESS`: T-Motor F60 Pro V, EMAX ECO II 2207), `FreestyleFrame` (TBS Source One V5), and the complete `FPVQuad("5in")` (needs `cadbuildr-electronics` + `cadbuildr-fluids`) |
| Chassis | `ChassisPlate` (hole grid, rect / round, `site()` mounting points) |
| Links & legs | `ServoLink`, `FemurLink` + `CurvedFootLink` (Sesame-style), `servo_leg()` |
| Sensors | `HCSR04`, `CameraModule`, `SensorMountBracket` |
| RC radio | `RCReceiver` (Archer R4 / R6), `ReceiverPack` (4 x AAA NiMH, 4.8 V) |
| Grippers | `ClawPalm`, `ClawJaw` |
| Assemblies | `PanTilt`, `Leg2DoF`, `Leg3DoF`, `RobotCar` (2WD + caster, optional ESP32), `ClawGripper`, `Quadruped`, `Hexapod` (+ `QuadrupedBody`, `HexapodBody`, gaits) |

```python
from cadbuildr.foundation import Assembly, show
from cadbuildr.robotics import HobbyServo, ServoHorn, ServoMountPlate, ServoLink, attach, drive, mount_servo

asm = Assembly()
plate = ServoMountPlate(model="SG90")
asm.ground(plate)
servo = HobbyServo(model="SG90")
mount_servo(asm, servo, plate.interface("servo"))      # ServoFlange -> ServoPocket
horn = ServoHorn(style="double", spline="21T")
joint = drive(asm, servo, horn, angle_deg=30)           # revolute, limited to +/-90
attach(asm, ServoLink(end="tip"), horn)                 # HornMount -> HornFace
joint.set(-45)                                          # re-pose: the link follows
show(asm)
```

```bash
python -m cadbuildr.foundation.library manifest cadbuildr.robotics
echo '{"item": "robotics:PanTilt", "inputs": {"pan": 40, "tilt": 20}}' | python -m cadbuildr.foundation.library eval
```

### Servos with a servo-frame envelope

`STS3215` (Feetech) and `DynamixelX330` (ROBOTIS XL330) are modelled in the
**servo frame** used by joint builders such as `cadbuildr-motion`'s
`ServoJoint` / `CompactJoint`: output axis on +Z through the origin, the case
running toward −X. Each class carries `ENVELOPE` (case extents, output and
back faces, spline, rear idler boss), `VARIANTS` (part number, mass, price,
datasheet) and `DEFAULT_VARIANT`.

```python
from cadbuildr.robotics import STS3215, DynamixelX330

servo = STS3215()              # variant "C001"
print(STS3215.ENVELOPE.output_face, STS3215.VARIANTS["C001"].part_number)
```

### Vendor-neutral actuator interface

`robotics.actuator` lets a joint take any rotary actuator. Every actuator
has the anchors `actuator_output` (output face, +Z = rotation axis,
interface `ActuatorOutput(pattern)`, **revolute** with `OutputSeat`) and
`actuator_mount` (housing face, `ActuatorMount(pattern)`, rigid with
`MountSeat`), and an `ACTUATOR` spec (`ActuatorSpec`: output and mount
`BoltCircle`s, face positions, axis). `STS3215` and `DynamixelX330` follow
it, and so do the vendor catalogs (`cadbuildr-vendor-myactuator`'s RMD-X /
RH / CEM / L), so a Dynamixel swaps for an RMD-X without touching the joint.
`FlangePlate(pcd, count, thread, seat="output"|"mount")` is a matching
adapter plate.

```python
from cadbuildr.robotics import BoltCircle, DynamixelX330, actuator_spec

spec = actuator_spec(DynamixelX330)    # output: 4 x M2 on PCD 11.31
print(spec.output.key, BoltCircle(26, 6, "M3").points())
```

## Pneumatics

Pneumatic components for CADbuildr: ISO 15552 / 6432 / 21287 cylinders with a sliding rod,
mountings and rod ends, push-in fittings and tubing, ISO 5599-1 valves, FRL units, Festo / SMC
part numbers and force / air / buckling calculators, all with typed interfaces.

`import cadbuildr.robotics.pneumatics` (library id `robotics.pneumatics`). Dimensions come from the ISO standards
and public vendor datasheets cited in `tables.py`; every part that mates carries a typed
interface, so a whole pneumatic axis is assembled with `connect`.

- **Cylinders**: `ISO15552Cylinder` (bores 32–125: profile barrel with sensor
  slots, end caps with the TG mounting threads RT, EE ports, front spigot, KK rod
  thread), `RoundCylinder` (ISO 6432 bores 8–25 with nose thread, mounting nut and
  rear eye; `series="SMC CJ2"` for CJ2 6/10/16), `CompactCylinder` (ISO 21287
  bores 20–100, mounting bores tapped from both ends, female or male rod). The
  piston rod is its own part on a slider joint: `stroke_position` animates it.
  `forces` gives F = p·A on both sides; `__checks__` checks Euler buckling of the
  extended rod with the mounting factor.
- **Mountings and rod ends**: `FootMounting` (MS1), `FlangeMounting` (MF1/MF2),
  `SwivelFlange` (MP2 clevis / MP4 eye), `TrunnionFlange` + `TrunnionSupport`,
  `RodClevis` (ISO 8140), `RodEye` + `SphericalBushing` (ISO 8139), `ClevisPin`.
- **Fittings and tubing**: `PushInFitting` (straight / elbow / tee / bulkhead,
  tube OD 4–12, R / G / NPT 1/8–1/2) built from a body and real collets;
  `TubePort` refuses a tube of the wrong OD. `PneumaticTube` / `TubeBend` (PU, PA
  with minimum bending radius; the bend is checked), `Silencer`,
  `FlowControlValve`.
- **Valves and air preparation**: `SolenoidValveEnvelope` (ISO 5599-1 sizes 1–3,
  5/2 and 5/3, keep-out), `ValveSubBase`, `ValveManifold`, `ValveOnSubBase`;
  `FRLModuleEnvelope`, `ModularSpacer`, `FRLUnit` (SMC AC20–AC40).
- **Vendors**: `parse_part_number` / `from_part_number` for Festo `DSBC-…`,
  `DSNU-…`, `ADN-…`, `QS…` and SMC `C96…` / `CP96…`, `CJ2…`, `KQ2…`.
- **Calculators**: `cylinder_force`, `air_consumption`, `buckling_check`,
  `max_stroke_for_load`.
- **Demo**: `PickAndPlaceAxis`, an ISO 15552 axis with a rod-clevis carriage
  carrying an ISO 6432 Z cylinder, fed by a 5/2 valve with fittings.

```python
from cadbuildr.foundation import Assembly, show
from cadbuildr.robotics.pneumatics import ISO15552Cylinder, FootMounting, RodClevis, PushInFitting

asm = Assembly()
cyl = ISO15552Cylinder(bore=50, stroke=200, stroke_position=100)
asm.ground(cyl)
asm.connect(FootMounting(50).interface("cylinder"), cyl.interface("rear_mount"))
asm.connect(RodClevis("M16x1.5").interface("rod"), cyl.interface("rod_end"))
asm.connect(PushInFitting("elbow", 8, "G1/4").interface("thread"), cyl.interface("port_rear"))
print(cyl.forces, [i for i in asm.check() if i["severity"] == "error"])
show(asm)
```

```bash
python -m cadbuildr.foundation.library manifest cadbuildr.robotics.pneumatics
echo '{"item": "robotics.pneumatics:ISO15552Cylinder", "inputs": {"bore": 63, "stroke": 320}}' | python -m cadbuildr.foundation.library eval
```

Agent recipes: [`SKILL.md`](SKILL.md).

## Hydraulics

Hydraulic fluid power for CADbuildr: SAE J1926 / ISO 6149 / ISO 1179 / NPTF ports, ISO 8434-1
24° cone, ORFS and JIC tube fittings, EN 10305-4 tube and EN 853 / SAE J517 hose assemblies,
ISO 6020-2 / ISO 6022 cylinders, ISO 4401 (CETOP) manifolds and valve keep-outs, power-unit
pieces, with pressure, flow-velocity, bend-radius and buckling checks.

`import cadbuildr.robotics.hydraulics` (library id `robotics.hydraulics`). Dimensions come from the standards and
public datasheets cited in `tables.py`; what a standard does not give is listed as `Estimated`.
Every part that mates carries a typed interface, so a circuit is assembled with `connect`.

- **Ports** (`ports.py`): `cut_port` machines SAE J1926-1 ORB (spot face *F*, O-ring
  counterbore *D x E* at 12/15°), ISO 6149-1 (d2, d5 x L1 at Z), ISO 1179-1 BSPP (d3 recess,
  type N / W spot face) and NPTF (1:16 taper bore) ports into any part, with a cosmetic thread
  and a `HydraulicPort` (port type, thread, pressure rating). `PortBlock`, `ORing` (AS568 -9xx /
  -0xx, ISO 6149 rings).
- **Tube fittings** (`fittings.py`): `TubeFittingBody` (straight, stud/GE, elbow, tee, bulkhead)
  with real 24° cone + tube stop (ISO 8434-1 L/S), ORFS seal face + O-ring groove (SAE J1453 /
  ISO 8434-3) or 37° flare nose (SAE J514); `TubeNut`, `CuttingRing`, `ORFSSleeve`, `JICSleeve`,
  `BulkheadLockNut`; `TubeFitting` (made up by `connect`). Stud ends only fit the matching port.
- **Tube and hose** (`lines.py`): `HydraulicTube`, `BentTube` (one bent tube along a polyline,
  bends tangent to the legs), rated by the Barlow formula (DIN 2413); `Hose`, `HoseStem`,
  `HoseFitting`, `HoseAssembly` for 1SN / 2SN (EN 853), 2SC (EN 857), 100R1AT / R2AT / R12
  (SAE J517) with bend-radius, pressure and velocity checks.
- **Cylinders** (`cylinders.py`): `ISO6020Cylinder` (bores 25–200, rods per ISO 6020-2, MP1 /
  MP3 / ME5 / MS2, BSPP EE ports, tie rods and nuts, rod on a slider joint) and
  `ISO6022CylinderEnvelope`; force (push / pull) and buckling (Euler / Tetmajer) checks.
- **Valves and manifolds** (`valves.py`): `cut_iso4401_seat` (sizes 03 / 05 / 07 / 08: ports, tapped
  bolts, pins), `Subplate`, `ManifoldBlock` (multi-station, cross-drilled galleries),
  `SolenoidValveEnvelope`.
- **Power unit** (`power.py`): `ReservoirTank`, `GearPumpEnvelope` (SAE J744 A / B two-bolt
  flange), `ElectricMotorEnvelope` (IEC B5 FF165 / FF215 / FF265), `BellHousing`,
  `CouplingEnvelope`, `SuctionStrainerEnvelope`, `ReturnFilterEnvelope`.
- **Calculators** (`calc.py`): `tube_rating`, `flow_velocity`, `cylinder_force`,
  `buckling_check`, `pressure_issue`, `velocity_issue`.
- **Demo**: `HydraulicPowerUnit`, a 40 l power unit with a CETOP 03 manifold driving an ISO
  6020-2 cylinder through 24° cone tube and a 2SN hose.

```python
from cadbuildr.foundation import Assembly, show
from cadbuildr.robotics.hydraulics import ISO6020Cylinder, TubeFitting, BentTube

asm = Assembly()
cyl = ISO6020Cylinder(bore=50, rod=28, stroke=200, mounting="MP1", pressure_bar=160)
asm.ground(cyl)
fit = TubeFitting("24DEG", "L12", "stud", "BSPP", "1/2")          # GE12L x G1/2 into the EE port
asm.connect(fit.interface("stud"), cyl.interface("port_cap"))
tube = BentTube(12, 1.5, [(0, 0, 0), (0, 0, 200), (250, 0, 200)])
asm.connect(tube.interface("a"), fit.interface("a"))
print(cyl.forces["push_n"], [i["message"] for i in asm.check() if i["severity"] == "error"])
show(asm)
```

```bash
python -m cadbuildr.foundation.library manifest cadbuildr.robotics.hydraulics
echo '{"item": "robotics.hydraulics:ManifoldBlock", "inputs": {"size": "03", "stations": 3}}' | python -m cadbuildr.foundation.library eval
```

Agent recipes: [`SKILL.md`](SKILL.md).

#### Simplifications

- Threads are cosmetic (major / minor diameters right, no helix); the hydraulic threads are
  UN / BSPP / NPTF forms the kernel thread op does not cover.
- 24° cutting rings have no internal cutting edges; the DKO O-ring on hose stems is not modelled;
  the JIC flare is merged into its sleeve; hose fittings are stem + ferrule in one solid.
- Hoses follow lines and arcs (no sag / free-form spline); routes are polylines.
- Cylinder gland seals, cushions and piston seals are not modelled; head / cap lengths, tie-rod
  pitch TG and MS2 lugs are catalogue estimates.
- Gallery and port cross-drillings overlap, so manifold / subplate / cylinder end volumes are
  approximate; ISO 4401 size 08 pilot / pin positions come from vendor drawings.

## License

MIT, see [LICENSE](LICENSE).
