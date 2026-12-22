---
name: cadbuildr-robotics
description: Things that move or push with cadbuildr.robotics — mechanisms (four-bar / slider-crank linkages with Grashof checks, disc cams from motion laws, Geneva drives, planetary / compound / worm gear trains from stdlib gears, rack & pinion and lead screw stages, belts, ratchets, flexures, coilovers), robotics (SG90 / MG90S / MG996R / DS3218 hobby servos, STS3215 bus servos, Dynamixel XL330, horns, brackets, TT / N20 / brushless motors, a one-line 5 in FPV quad, wheels, chassis plates, legs, pan-tilt, grippers, sensor mounts, RC receivers), pneumatics (ISO 15552 / 6432 / 21287 cylinders, mountings, rod ends, push-in fittings, tubing, ISO 5599-1 valves, FRL units, Festo / SMC part numbers) and hydraulics (SAE J1926 / ISO 6149 / ISO 1179 ports, 24° cone / ORFS / JIC fittings, tube and hose, ISO 6020-2 cylinders, ISO 4401 manifolds, power units) — placed by interface connects, every moving joint posed by value.
---

# cadbuildr-robotics

One library, four sub-libraries. Import the one you need:

- `cadbuildr.robotics.mechanisms`: linkages, cams, intermittent drives, gear trains, stages, flexures.
- `cadbuildr.robotics`: servos, horns, brackets, motors, wheels, legs, robot assemblies.
- `cadbuildr.robotics.pneumatics`: compressed-air cylinders, fittings, tubing, valves.
- `cadbuildr.robotics.hydraulics`: hydraulic ports, fittings, tube and hose, cylinders, manifolds.

Item ids are `robotics:<Class>` and `robotics.<sub>:<Class>`. The old imports
(`cadbuildr.mechanisms`, `cadbuildr.pneumatics`, `cadbuildr.hydraulics`) still
work for one release but warn; write the new ones.

## Mechanisms

Things that **move**. Use this library instead of hand-placing rotated links
or hand-computing gear angles. Every assembly:

- is built by `ground` + `connect` on interfaces (no `translate`, no `tf=`);
- has a **pose input** (`crank_angle`, `cam_angle`, `driver_angle`,
  `input_angle`, `pinion_angle`, `screw_angle`) and `set_pose(value)`;
- closes kinematic loops with `connect` (a wrong solution raises
  `LoopMismatch`; `assembly.check()` reports `loop` errors after a change);
- couples gears / racks / screws with foundation **joint relations**
  (`GearRelation`, `RackPinionRelation`, `ScrewRelation`): set one joint,
  the rest follow.

```python
from cadbuildr.foundation import show
from cadbuildr.robotics.mechanisms import FourBar, PlanetaryGearbox, GenevaDrive, CamFollower
```

### Size first, build second (pure math, no CAD)

```python
from cadbuildr.robotics.mechanisms.kinematics import (
    grashof, fourbar_pose, fourbar_input_range, transmission_angle,
    slider_crank_pose, CamProgram, cam_profile_points, cam_pressure_angle,
    geneva_geometry, geneva_wheel_angle, planetary_check, compound_ratio,
    worm_ratio, belt_length, belt_center_distance, lead_travel, rack_travel,
    notch_hinge_stiffness, parallel_flexure_stiffness, scissor_lift_height,
)
grashof(100, 30, 90, 70).kind         # 'crank-rocker' (ground, crank, coupler, rocker)
fourbar_input_range(100, 70, 30, 80)  # (lo, hi) rad for a rocker input, None if it turns fully
planetary_check(15, 12, 3)            # .ok, .ring == 39, .ratio == 3.6, .problems
belt_center_distance(400, 20, 40)     # mm for a 400 mm belt
```

Kinds: `crank-rocker` (shortest = crank), `double-crank` (shortest = ground,
drag link), `rocker-crank` (shortest = rocker), `double-rocker` (shortest =
coupler), `change-point` (s + l = p + q), `triple-rocker` (non-Grashof).

### Actuators: swap a servo for a joint module

`robotics.actuator` is the vendor-neutral contract. Every actuator (the
servo-frame `STS3215` / `DynamixelX330`, and vendor catalogs such as
`cadbuildr-vendor-myactuator`'s RMD-X / RH / CEM / L) has the anchors
`actuator_output` (output face, +Z = rotation axis) and `actuator_mount`
(housing face), and a class-level `ACTUATOR` (`ActuatorSpec`: `output` /
`mount` `BoltCircle`, `output_z`, `mount_z`, `mount_normal`, `axis`).
`BoltCircle(pcd, count, hole, depth, angle0)` (defined in
`cadbuildr.stdlib.standards`, re-exported here) gives `.key` (`"6xM3@PCD26"`,
the interface `pattern`), `.points()`, `.drill_d`, `.clearance_d`. A `None`
pattern matches any seat. Size brackets from `actuator_spec(cls)` before
building; `is_actuator(obj)` tells you whether something follows the contract.
Write joints against `actuator_output` / `actuator_mount`, never a vendor
anchor name, and the actuator is swappable.

### Recipes

**Four-bar** — pivots A (origin) and D (+X, `ground` away):

```python
fb = FourBar(ground=100, crank=30, coupler=90, rocker=70, crank_angle=45,
             branch="open", coupler_point=45, coupler_offset=25)
fb.grashof.kind, fb.transmission_angle_deg
fb.set_pose(120)                       # re-solve and move every link
fb.links["coupler"].anchor("p_top")    # the coupler point (traces the curve)
```

Chebyshev straight-line preset: `FourBar(ground=100, crank=125, coupler=50,
rocker=125, coupler_point=25, branch="crossed", crank_angle=70)` — the
coupler midpoint stays within 0.25 mm of a line for crank 40..95 deg.
An input past a rocker's limit raises `LinkageLockError` naming the range.

**Slider-crank**: `SliderCrank(crank=30, rod=90, crank_angle=30)`;
`.stroke`, `.pose.x`, `.set_pose(deg)`. **Scotch yoke**:
`ScotchYoke(crank=30, crank_angle=30)`; `.yoke_x == crank * cos(angle)`.

**Cam**: `CamFollower(cam_angle=0, base_radius=25, lift=10, rise_deg=120,
dwell_deg=60, return_deg=120, law="cycloidal", follower="roller")` — laws
`cycloidal` (default, no jerk spikes), `harmonic`, `polynomial_345`,
`uniform`; followers `roller`, `flat`, `knife`. An undercut profile raises
`CamError` (raise `base_radius`). Standalone part: `DiscCam(...)` (Bore
interface on `axis` for a stdlib `Shaft`).

**Geneva**: `GenevaDrive(driver_angle=0, slots=6, center_distance=60)` —
`driver_angle` 0 = pin at the bottom of a slot; the wheel indexes 360/n per
turn (`wheel_angle_deg`), locked by the driver's disc otherwise.

**Planetary gearbox** (ring fixed, sun in, carrier out):

```python
pg = PlanetaryGearbox(input_angle=0, sun=15, planet=12, planets=3, module=1.5,
                      bearing="608")
pg.ratio                 # 3.6 = 1 + ring / sun
pg.set_input_angle(360)  # carrier_angle_deg == 100
```

Uses stdlib `SpurGear` (sun, planets), `DeepGrooveBearing` (input + carrier
bearing), `Shaft`; `RingGear`, `PlanetCarrier`, `GearPlate` from here.
Bad tooth counts raise `GearTrainError` with `planetary_check` problems.

**Belt**: `BeltDrive` uses a real GT2 belt section (PLD 0.254, teeth in the
pulley grooves). **Worm wheel**: `WormWheel` is throated and helical.

**Gear pair / idler train**: `SimpleGearTrain(z_input=12, z_idler=0,
z_output=36)`; `.ratio`, `.set_input_angle(deg)`, `.output_joint`.

**Rack & pinion**: `RackPinionStage(pinion_angle=0, module=1.5,
pinion_teeth=20)`; `.travel` = angle x pitch radius.

**Lead screw**: `LeadScrewStage(screw_angle=0, span=200)`; travel per turn
= the screw's lead (`.lead`, from stdlib `LeadScrewT8`; pass `lead=` to
override); `.travel` = -lead per turn for a right-hand thread
(`left_hand=True` reverses); `with_thread=False` for speed.

**Flexures**: `NotchHinge(neck=0.6, radius=3, material="Aluminium 7075-T6")`
-> `.stiffness` (N·mm/rad), `.max_angle_deg`; `ParallelFlexure(...)` ->
`.stiffness` (N/mm), `.max_deflection` (mm).

**Compound / worm / belt / ratchet**: `CompoundGearTrain(z1=12, z2=36, z3=12,
z4=36)` (ratio 9, raises `GearTrainError` when a gear hits the next shaft);
`WormDrive(wheel_teeth=30, starts=1)` (`.ratio`, `.self_locking`,
`.efficiency`, `with_thread=False` for speed); `BeltDrive(teeth_1=20,
teeth_2=40, belt_teeth=200)` (`.center_distance` from the belt length);
`RatchetPawl(teeth=12)` (`.pawl_angle_deg`, `.pawl_lift`).

**Toggle clamp / scissor lift**: `ToggleClamp(handle_angle=33)`
(`.toggle_angle`, `.over_center`, `.mechanical_advantage`);
`ScissorLift(stages=3, arm_length=120, lift_angle=30)` (`.height`).

**Closed planetary**: `PlanetaryGearbox(cover=True, bolts=6)` adds the cover,
output bearing and DIN 912 screws (`polar_pattern`).

**Coupler curves / Watt**: `fb.coupler_curve(72)` -> `[(deg, x, y)]`;
`watt_linkage(rocker=50, coupler=40)` -> FourBar inputs of a Watt
straight-line linkage; `fb.mechanical_advantage`.

### Wheels, pedals, suspension, small vehicles

```python
from cadbuildr.robotics.mechanisms import BikeWheel, CrankAndPedal, BalanceBike, BikeTrailer, Coilover
## The bicycle parts live in cadbuildr-cycles (re-exported here); see its SKILL.md.
BikeWheel(size="12in", position="rear")   # ISO 5775 + front / rear hub O.L.D.; axle_l / axle_r = HubEnd
CrankAndPedal(length=95, thread="1/2-20", side="left")  # left pair is left-hand; 2 deg square taper
BalanceBike(steer=20)                      # fork turns about the head tube; .trail in mm
BikeTrailer(size="20in", width=600, length=800, drawbar=900)
Coilover(size="210x50", travel=25)         # travel pose; .spring_rate (N/mm), .spring_force (N)
```

Shocks (bikes / suspension map §5): `SHOCK_SIZES` is the full SRAM grid,
eyelet 190-250 and trunnion 165-225 ("185x50 trunnion"), plus imperial
('8.5x2.5"'). The eyelet is 12.7 wide on a 15 mm bushing; the frame clevis
gap is the reducer width (`hardware_width=`, a frame property, 15-70).
The spring is picked by rate x stroke label (`spring_rate=` lb/in,
`brand="Sprindex"` ID 38.3 / `"Fox"` ID 35.2 + `free_length=`), its wire
solved from EN 13906-1, and its OD kept inside the 60 mm envelope.
`Coilover.rate_for(rider_kg, leverage_ratio, stroke, sag=0.25)` and
`shock.sag(rider_kg, leverage_ratio)` use rider x 60 % rear bias x LR.
Never model the eye as the hardware width or invent spring wire for a
named rate.

Two different `Coilover` poses in ONE assembly do not paint in the Prototype
viewer (0.1.15); show one pose per file.

### Build your own mechanism from the parts

Links stack layer on layer: `Link(length, width, thickness, pin)` has
`a_bottom` / `b_bottom` (`PivotBottom`) and `a_top` / `b_top` (`PivotTop`);
`connect(link.interface("a_bottom"), other.interface("b_top"), angle=rad)`
is a revolute joint whose angle is measured from the lower link's +X.
Sliders: `SlideShoe` on `SlideWay` (slider joint, +Z of the way = stroke).

```python
from cadbuildr.foundation import Assembly
from cadbuildr.robotics.mechanisms import Link
asm = Assembly(); g = Link(length=100, role="ground"); asm.ground(g)
crank = Link(length=30, role="crank")
j = asm.connect(crank.interface("a_bottom"), g.interface("a_top"), angle=0.5).joint
j.set_angle(1.0)          # moves it (and everything jointed to it)
```

Couple joints linearly with relations instead of computing child angles:
`asm.add_relation(GearRelation(driver=j1, driven=j2, ratio=z1/z2, reverse=True))`.

### Don't

- Don't `translate` / `rotate` links into a pose — set the pose input.
- Don't hand-roll involute gears: stdlib `SpurGear` + `RingGear` + `Rack`.
- Don't swallow `LinkageLockError` / `GearTrainError` / `CamError`: change
  the dimension they name.

## Robotics

**Owner of servos and horns.** `HobbyServo`, `BusServo`, `ServoHorn` and the
spline tables (`SPLINES`, serrated `spline_points`) live here; stdlib's
older `Servo` / `ServoHorn` are simplified stand-ins — use these.

Robot building blocks you would buy or print for a maker robot. **Never model
a servo, horn, bracket, TT motor or wheel by hand, and never place them with
translate/rotate — connect them through their interfaces and pose them with
joint angles.**

```python
from cadbuildr.foundation import Assembly, show
from cadbuildr.robotics import (
    HobbyServo, ServoHorn, ServoMountPlate, ServoLink, mount_servo, drive, attach,
)

asm = Assembly()
plate = ServoMountPlate(model="SG90")                 # output axis on the plate origin
asm.ground(plate)
servo = HobbyServo(model="SG90")
mount_servo(asm, servo, plate.interface("servo"))     # ears on the plate (rigid)
horn = ServoHorn(style="double", spline="21T")
arm = drive(asm, servo, horn, angle_deg=30)           # revolute, limits = servo travel
attach(asm, ServoLink(model="SG90", end="tip"), horn) # link screwed on the horn
arm.set(-45)                                          # re-pose: everything downstream follows
assert [i for i in asm.check() if i["severity"] != "info"] == []
show(asm)
```

### Ready-made mechanisms (start here)

| Want | Use | Pose inputs / methods |
|---|---|---|
| Pan-tilt head (+ HC-SR04) | `PanTilt(model="SG90", pan=0, tilt=0, head="HC-SR04", screws=False)` | `pan`, `tilt`; `set_pose("look_left")` |
| 2-DoF leg | `Leg2DoF(model, femur_length=0, tibia_length=0, hip, knee)` | `set_pose("stand")`, `.chain.hip.set(deg)` |
| 3-DoF leg (hexapod / quadruped) | `Leg3DoF(model, coxa, femur, tibia)` | `set_pose("lift")` |
| 2WD robot car | `RobotCar(wheel="TT 65x26", sensor=True, board="ESP32 DevKit")` | `wheel_angle`, `set_wheel_angle(deg)` |
| Quadruped (8 servos) | `Quadruped(model, pose="stand", gait="none", frame=0, on_floor=True)` | `set_leg_pose({"front_left": (hip, knee)})`, `play(trot(), i)`, `rest_on_floor()` |
| Hexapod (18 servos) | `Hexapod(model, pose="stand", gait="tripod", frame=1)` | `set_leg_pose({"l1": (coxa, femur, tibia)})`, `play(wave(), i)` |
| Servo claw gripper | `ClawGripper(model="SG90", length=55, opening=30)` | `opening` (0 = closed); `set_pose("open")` |

Named poses are also the manifest configurations (`POSES` dict on the class).
Lengths of `0` mean "auto from the servo" (shortest collision-free link).

### Catalog

- **Servos**: `HobbyServo(model)` — `SERVOS`: `SG90`, `MG90S` (frame `micro`,
  spline `21T`), `MG996R`, `DS3218` (frame `standard`, `25T`);
  `BusServo("STS3215")` (frame `sts3215`, 360 deg). `servo_spec(model)` gives
  the table row (case, ears, `shaft_dx`, `travel_deg`, torque, mass).
- **Horns**: `ServoHorn(style="single|double|cross|disc", spline="21T|25T", arm_length=0)`.
- **Brackets**: `ServoMountPlate(model, legs=False)` (flat or a standing pan
  base); `ServoBracket(model)` (cradle: servo on its side, rides a horn by
  its floor); `HornBracket(spline, reach, height, front="plain|hc-sr04")`
  (L tilt head); `UBracket(model)`.
- **Links**: `ServoLink(model, length, end="servo|tip")`, Sesame-style
  `FemurLink(...)` and `CurvedFootLink(hub="horn|spline")`; gripper parts
  `ClawPalm(model, length)` (pocket + fixed jaw) and `ClawJaw(spline, length)`.
- **Drive**: `TTMotor()`, `N20Motor(ratio)`, `MotorMountBracket(model="TT|N20", hand)`,
  `Wheel(model="TT 65x26|N20 34x7|N20 43x19")`, `OmniWheel`, `MecanumWheel(hand)`,
  `CasterBall(ball="3/8 in|1/2 in|3/4 in", height=0)`.
- **Drones** (published numbers, `[Sn]` keys in the docstrings):
  - `OutrunnerMotor(size)` from `OUTRUNNERS` (`0802`, `1103`, `1404`,
    `2207`, `2306`, `2807`): base `patterns` (16 x 16 and 19 x 19 M3 for
    22xx; 9 / 12 M2 for 1404), `shaft_d`, `prop_mount_d` (2207: 4 mm shaft,
    5 mm M5 prop mount), body. Interfaces `mount` (`PlaneFace`, base) and
    `prop_shaft` (`Shaft(prop_mount_d)`) for a `cadbuildr.fluids.Propeller`
    `bore`. Unknown bodies raise `UnknownMotorValue` naming the input to
    pass (`OutrunnerMotor("1404", bell_d=18, height=16)`).
  - `QuadFrame(class_)`: `"2in"` … `"7in"`; wheelbase = middle of the class
    range [S28], arm thickness = low end of [S29], motor slots for the
    class's default motor, stack holes 30.5 / 20 / 25.5 (ISO 273 clearance).
    Interfaces `motor_0..3` and `stack` (`PlaneFace`, +Z). `frame.rotation`
    = `("ccw", "cw", "ccw", "cw")` for the props; `frame.tip_gap` is the
    prop tip clearance (no sourced minimum: report it). 6 / 7 in need
    `arm_t`, 2 in needs `motor_hole_d` (M1.4).
  - **A complete drone: `FPVQuad("5in")`** (map 3.5, [S95]-[S105]). One
    line builds a flyable 5 in freestyle quad from real SKUs: TBS Source One
    V5 frame, 4 x T-Motor F60 Pro V 2207.5, HQ 5x4.3x3 props (CCW/CW pairs),
    SpeedyBee F405 V4 + BLS 55A stack with capacitor and XT60 pigtail, Caddx
    Ratel 2 at `camera_tilt=25`, TBS Unify Pro32 HV + Foxeer Lollipop 4 Plus,
    RadioMaster RP1 in antenna tubes, Tattu R-Line V3 6S 1300 on a pad with
    two straps. Override a part with `motor=` / `battery=` (or
    `quad_build("5in", **overrides)` / `QUAD_BUILDS`); `upto="frame|motors|
    props|stack|radios|battery"` stops after a build step (demo frames).
    Electronics come from `cadbuildr.electronics.fpv`, props from
    `cadbuildr.fluids`: install both.
  - `BrushlessMotor(sku, arm_t, lead_length, prop_hub_h)` from `BRUSHLESS`
    (`tmotor-f60-pro-v`, `emax-eco-ii-2207`): base with the 16 x 16 M3
    pattern, 12N14P wound stator, 14 magnets, bell with cap windows, M5
    shaft, washer + nylock, three leads, four M3 screws sized by
    `motor_screw_length(arm_t, base_h)` (never into the stator). Interfaces
    `mount` and `prop_shaft` like `OutrunnerMotor`.
  - `FreestyleFrame(sku)` / `add_frame(asm, sku, camera_tilt)` from
    `FREESTYLE_FRAMES`: bottom plate, 4 arms (taper, motor slots), middle
    plate (`stack`, `rx`), camera side plates with the 19 mm cage, 30 mm
    standoffs, top plate (`pad` at `pad_x`, `strap_0/1`, `vtx`, `antenna`
    centred between the rear standoffs, `rx_tube_0/1` on the rear
    standoffs), all screws. Layout rules the tests enforce: the VTX
    antenna and the RX tubes stay > 5 mm outside every prop's swept disc
    (tubes may instead rise above the prop plane), the pack sits inside
    the motor rectangle, `battery_x` (default 6 mm) forward. Parts: `FramePlate`, `FrameArm`,
    `RoundStandoff`, `CameraSidePlate`, `BatteryPad`, `BatteryStrap`,
    `AntennaMount`.
- **Chassis**: `ChassisPlate(length, width, pitch, shape="rect|round")`;
  `plate.site(name, x, y, side="top|bottom", yaw_deg=0)` makes a `PlaneFace`
  mounting site anywhere on the plate (`SiteError` off the plate).
- **Sensors**: `HCSR04()`, `CameraModule(model)`, `SensorMountBracket(model, lift=0)`.

### RC radio gear (`cadbuildr.robotics.rc`)

| Item | Inputs / anchors |
|---|---|
| `RCReceiver(model)` | `RC_RECEIVERS`: "Archer R4" 30 x 17 x 6.2 mm, 3.8 g [R1]; "Archer R6" 33 x 15 x 9.7 mm, 3.5 g [R2]; anchors `base` / `top` (PlaneFace), `ch_<k>` pin tips |
| `ReceiverPack(layout, lead_length, folded)` | `RECEIVER_PACKS` 4 x AAA (IEC R03 envelope [R3]) "2x2" or "flat", 4.8 V; `base`, `top`, `plug`; `mass_g`; `folded=True` lays the lead back over the pack (fits a fuselage nose); `front_x` |

Header position, antenna length and NiMH cell mass are `_EST` constants.
Sit both on a tray or fuselage floor: `asm.connect(rx.interface("base"), tray.interface("receiver"))`.

### Interfaces (what connects to what)

| Male | Female | Joint |
|---|---|---|
| `ServoFlange(frame)` servo `flange` | `ServoPocket(frame)` bracket `servo` | rigid |
| `ServoOutput(spline)` servo `output` | `HornSpline(spline)` horn `spline` (or `CurvedFootLink(hub="spline").knee`) | **revolute** |
| `HornFace` horn `face` | `HornMount` link / bracket `horn` | rigid |
| `MotorFace(model)` motor `mount` | `MotorMount(model)` bracket `motor` | rigid |
| `MotorShaft(shaft)` motor `shaft` | `WheelBore(shaft)` wheel `bore` | **revolute** |
| `SensorFace(model)` sensor `face` | `SensorMount(model)` bracket `sensor` | rigid |
| `PlaneFace` bracket `base` / caster `top` | `PlaneFace` plate `site(...)` | rigid |
| `PlaneFace` outrunner `mount` | `PlaneFace` quad frame `motor_k` | rigid |
| `Shaft(d)` outrunner `prop_shaft` | `Bore(d)` aero `Propeller.bore` | cylindrical |
| `PlaneFace` brushless `mount` | `PlaneFace` frame arm `motor` | rigid |
| stdlib `ScrewHead` | servo `ear_1/2` `ScrewHole` (group `ears`) | rigid |
| `ActuatorOutput(pattern)` any actuator `actuator_output` | `OutputSeat(pattern)` `FlangePlate(seat="output").seat` / your link | **revolute** |
| `ActuatorMount(pattern)` any actuator `actuator_mount` | `MountSeat(pattern)` `FlangePlate(seat="mount").seat` / your bracket | rigid |

Mismatched sizes raise `IncompatibleInterfaces` (an SG90 in an MG996R pocket,
a 21T horn on a 25T output).

### Recipes

**Servo chain** (`kinematics`): `mount_servo(asm, servo, pocket)`;
`j = drive(asm, servo, horn_or_spline_iface, angle_deg, limits_deg=None, reverse=False)`
returns a `ServoJoint` (`.set(deg)`, `.angle_deg`, `.joint`); `attach(asm,
link, horn, mount="horn")`; `screw_ears(asm, servo)` puts stdlib DIN 912
screws in both ears. Angles are degrees from mid-travel; outside the travel
(or `limits_deg`) raises `ServoTravelError` before anything moves.

**Your own leg** (e.g. Sesame): `chain = servo_leg(asm, hip_servo, femur,
foot, model="SG90", hip=-58, knee=61, femur_seat="knee_servo",
foot_mount="knee")` → `LegChain(hip_servo, knee_servo, femur, foot, hip, knee, horns)`.
`hip_servo` must already be placed (ground it, or `mount_servo` it on the body).

**Horn clocking**: `drive(..., zero_deg=-32)` — the servo position where the
pose reads 0 (build a leg standing, pose 0 = stand); `j.servo_deg` is what
you send the servo. `servo_leg(..., hip_zero=, knee_zero=, knee_reverse=)`.

**Both faces**: `ServoLink` has `horn` / `horn_top` and `servo` /
`servo_under`; `FemurLink` `horn` / `horn_top` (style `round4`) and
`knee_servo` / `knee_servo_under`; `CurvedFootLink` `knee` / `knee_top`.
`ServoHorn(style="round4")` is the 4-screw round horn the femur is drilled
for; `servo_leg` picks the femur's horn style by itself.

**Turning hip**: `servo_leg3(asm, coxa_servo, femur, foot, coxa=, hip=, knee=, coxa_reverse=)`
(coxa -> cross horn -> `ServoBracket` cradle -> hip servo -> `servo_leg`).

**Many legs**: `apply_leg_poses(legs, {"front_left": (hip, knee), ...})`
(3 angles for a `servo_leg3` chain; all checked before anything moves);
gaits `trot()`, `creep()`, `tripod()`, `wave()` -> `Gait.keyframes`,
`gait.play(legs, i)`.

**Stand on the floor**: call `ground_on_toes(asm, body, [])` instead of
`asm.ground(body)`, connect everything, then after each pose
`ground_on_toes(asm, body, [c.toe for c in legs.values()], toe_radius=3.5)`:
the body tilts / drops so the lowest toes touch Z = 0 (three-point support
plane, or a pitch-only line for two diagonal contacts). `floor_anchor(...)`
just returns that floor anchor.

**Posable assembly**: subclass `Posable, Assembly`, set `POSES: ClassVar[...]`,
register joints with `self.add_servo_joint(joint, "hip")`; `set_pose(name |
{joint: deg})` checks every angle before moving anything.

**Robot on a deck**: `plate = ChassisPlate(...)`; `asm.ground(plate)`;
`asm.connect(bracket.interface("base"), plate.site("hip_fl", 40, 30))`;
`mount_board(asm, ESP32DevKit(), plate.site("board", -30, 0))` seats a
`cadbuildr.electronics` board.

### Rules

- Place with interfaces; `asm.check()` must have no non-info issue.
- Poses are joint angles (`set_pose`, `ServoJoint.set`), never transforms.
- Pick sizes from the tables (`SERVOS`, `WHEELS`, `CASTER_BALLS`, `MOTORS`,
  `OUTRUNNERS`, `FRAME_CLASSES`, `CAMERAS`); a missing model is a table row, not a one-off class.
- Frames: every anchor's +Z is its face's outward normal; servo +X points
  from the case centre toward the output shaft (`shaft_dx`).

## Pneumatics

Use it for anything with compressed air: actuators, their mountings, fittings,
tubes, valves and air preparation. Never model a cylinder as a box and a rod as a
cylinder you move by hand, never guess a rod thread or a mounting pattern: the
library has the ISO dimensions and the interfaces. Needs `cadbuildr-foundation`,
`cadbuildr-stdlib`.

```python
from cadbuildr.foundation import Assembly, show
from cadbuildr.robotics.pneumatics import ISO15552Cylinder, FootMounting, RodClevis, ClevisPin, PushInFitting, PneumaticTube

asm = Assembly()
cyl = ISO15552Cylinder(bore=50, stroke=200, stroke_position=100)   # rod on a slider joint
asm.ground(cyl)
asm.connect(FootMounting(50).interface("cylinder"), cyl.interface("rear_mount"))
asm.connect(FootMounting(50).interface("cylinder"), cyl.interface("front_mount"))
clevis = RodClevis("M16x1.5")                                       # ISO 8140, KK of bore 50
asm.connect(clevis.interface("rod"), cyl.interface("rod_end"))
fit = PushInFitting("elbow", 8, "G1/4")                             # EE of bore 50 is G1/4
asm.connect(fit.interface("thread"), cyl.interface("port_rear"))
asm.connect(PneumaticTube(8, "PU", 400).interface("end_a"), fit.interface("tube"))
print(cyl.forces)                       # {'extend_n': 1178.1, 'retract_n': 989.6, ...} at 6 bar
print([i for i in asm.check() if i["severity"] == "error"])   # [] (buckling checked too)
show(asm)
```

### Cylinders (frame: +Z along the rod, rear face on z = 0)

| Class | Standard | Bores | Interfaces |
|---|---|---|---|
| `ISO15552Cylinder(bore, stroke, stroke_position)` | ISO 15552 | 32 40 50 63 80 100 125 | `front_mount` `rear_mount` (`CylinderMount`, TG pattern), `rod_end` (`PistonRodEnd` KK), `port_front` `port_rear` (`PortThread` EE) |
| `RoundCylinder(bore, stroke, stroke_position, series=)` | ISO 6432 / `series="SMC CJ2"` | 8-25 / 6 10 16 | `front_mount` (nose), `rear_eye` (`PivotHole`), `rod_end`, ports (M5 / G1/8) |
| `CompactCylinder(bore, stroke, rod_end="female"/"male")` | ISO 21287 | 20-100 | `front_mount` `rear_mount`, `rod_end`, ports; body groups `front_threads` / `rear_threads` (tapped `ScrewHole`) |

- `stroke_position` is the slider offset (0 = retracted); out of range -> `StrokeError`.
- `cyl.forces` (F = p A, annulus on return), `pressure_bar=`, `load_n=`, `mounting=`
  (`fixed-free`, `pinned-pinned`, `fixed-guided`, `fixed-pinned`, `fixed-fixed`),
  `buckling_safety=` drive the `pneumatics.buckling` check (error when the rod buckles).
- Parts: `ProfileBarrel`, `CylinderCap`, `PistonRod`, `RodNut`, `RoundCylinderBody`,
  `NoseNut`, `CompactCylinderBody`. Threads are recorded in `part.threads`
  (designation, major, minor, pitch, length); `modeled_threads=True` adds the helical KK.

### Mountings and rod ends

`FootMounting(bore)` (MS1), `FlangeMounting(bore)` (MF1/MF2), `SwivelFlange(bore, kind="clevis"|"eye")`
(MP2 / MP4, `pivot` = `PivotHole`), `TrunnionFlange(bore)` (`pin_pos` / `pin_neg` = `TrunnionPin`),
`TrunnionSupport(pin_d)` (`bearing` = `TrunnionBearing`, revolute), `RodClevis(thread)` (ISO 8140,
`rod` + `pivot`), `RodEye(thread)` + `SphericalBushing(thread)` (ISO 8139), `ClevisPin(d, grip, inner=)`
(`shoulder` / `inner` = `PivotPin`). Mountings connect by `interface("cylinder")` to
`front_mount` / `rear_mount`; feet hang below the ports with the default clock.

### Fittings, tubing, silencers, flow controls

```python
from cadbuildr.robotics.pneumatics import PushInFitting, PneumaticTube, TubeBend, Silencer, FlowControlValve
PushInFitting("straight", 6, "R1/8")    # KQ2H06-01AS; "G1/8", "1/8 NPT" too; part_number set for the BOM
PushInFitting("tee", 8); PushInFitting("bulkhead", 10, panel_thickness=4)
PneumaticTube(6, "PU", 500)             # min_bend_radius 15 (SMC TU0604); "PA" = nylon T0604 (24)
TubeBend(8, "PA", radius=30)            # check(): error, below 48 mm
Silencer("G1/4"); FlowControlValve(6, "R1/8")
```

`TubePort` seats a tube at the insertion depth M and refuses another OD
(`IncompatibleInterfaces ... TubeSizeMismatch`). `FittingThread` into `PortThread`:
size and form must match (`ThreadMismatch`); an R taper in a G port connects with a
`thread_form` warning.

### Valves and FRL

`ValveOnSubBase(size=1, function="5/2 double solenoid")` (`port_1` .. `port_5`, `base`),
`SolenoidValveEnvelope(size, function)` (keep-out, `ValveFace`), `ValveSubBase(size)`,
`ValveManifold(size, stations)` (`seat{i}`, `port{i}_2/4`, common `port_1/3/5`).
Functions: `5/2 single solenoid`, `5/2 double solenoid`, `5/3 closed / exhaust / pressure centre`.
`FRLUnit("AC20", port="1/4", thread_type="Rc"|"G"|"NPT")` (`port_in`, `port_out`, `gauge`).

### Vendor part numbers

```python
from cadbuildr.robotics.pneumatics import parse_part_number, from_part_number
parse_part_number("DSBC-32-100-PPVA-N3")   # {'item': 'ISO15552Cylinder', 'inputs': {'bore': 32, 'stroke': 100}, ...}
from_part_number("KQ2L06-01AS")            # PushInFitting elbow 6 mm R1/8, BOM part number kept
## Festo DSBC / DSNU / ADN / QS QSL QST QSS; SMC C96 / CP96, CJ2, KQ2H / L / T / E
```

### Calculators

```python
from cadbuildr.robotics.pneumatics import cylinder_force, air_consumption, buckling_check, max_stroke_for_load
cylinder_force(50, 20, 6)                         # extend 1178 N, retract 990 N
air_consumption(32, 12, 100, 6, cycles_per_min=20)  # NL per cycle / per minute
buckling_check(12, 1525, 1500, "fixed-free")      # {'ok': False, 'euler_n': ..., 'allowable_n': ...}
```

### Demo

`PickAndPlaceAxis(x_position=, z_position=, payload_kg=)`: ISO 15552 Ø32 on two feet, rod
clevis + pin + carriage, ISO 6432 Ø16 vertical cylinder, 5/2 valve on a sub-base with
fittings and silencers; checks payload lift and lists the (unrouted) tube runs.

### Not modelled

Tube routing between ports (tubes are straight or one bend), valve spools / coils
(envelopes), cushioning screws, M5 push-in fittings, the ISO 5599-1 seat layout
(bolt / orifice positions estimated).

## Hydraulics

Use it for oil hydraulics: ports, fittings, tube, hose, cylinders, valves on
manifolds and the power unit. Never draw a port as a plain hole or a fitting as
a hex prism, never guess a thread, a cone or a CETOP pattern: the library has the
standard dimensions and typed interfaces that refuse mismatches. Needs
`cadbuildr-foundation`, `cadbuildr-stdlib`.

```python
from cadbuildr.foundation import Assembly, show
from cadbuildr.robotics.hydraulics import ISO6020Cylinder, TubeFitting, BentTube, ManifoldBlock, SolenoidValveEnvelope

asm = Assembly()
man = ManifoldBlock("03", stations=2, port_type="BSPP")           # CETOP 03, G1/4 ports
asm.ground(man)
asm.connect(SolenoidValveEnvelope("03", 2).interface("face"), man.interface("seat_1"))
fit = TubeFitting("24DEG", "L10", "stud", "BSPP")                 # GE10L x G1/4
asm.connect(fit.interface("stud"), man.interface("port_A1"))      # ORB / ISO 6149 studs are refused
tube = BentTube(10, 1.5, [(0, 0, 0), (0, 0, 120), (200, 0, 120)], system_pressure_bar=160, flow_lpm=8, line="pressure")
asm.connect(tube.interface("a"), fit.interface("a"))
print([i["message"] for i in asm.check() if i["code"].startswith("hydraulics")])
show(asm)
```

### Recipes

- **Port in your own block**: subclass `HydraulicPart` (from `cadbuildr.robotics.hydraulics._geom`) or use
  any of its parts, then `cut_port(part, "p1", pos, normal, "ISO6149", "M18x1.5")`. The anchor
  sits on the spot face; the interface is `HydraulicPort`. Sizes: `port_sizes("ORB")`.
- **Fittings**: `TubeFittingBody(system, size, shape, stud, stud_size)`; systems `24DEG`
  (`L6`..`L42`, `S6`..`S38`), `ORFS` (-4..-24), `JIC` (-4..-32). `TubeFitting(...)` adds the
  nut + cutting ring / sleeve (+ ORFS O-ring); `open_ends="a"` leaves the male end for a hose
  swivel. Default stud per size: `stud_for(system, size, port_type)` (ISO 8434-1 Table 1).
- **Tube**: `HydraulicTube(od, wall, length)` / `BentTube(od, wall, points, bend_radius)`.
  When the route is in your assembly frame, pass `a_x=` = the socket's x axis (see
  `demos.world_pose(asm, part, anchor, with_x=True)`) so `connect` keeps the route in place.
  `tube_rating(od, wall, grade)` is DIN 2413 Barlow.
- **Hose**: `HoseAssembly(hose, dash, system, size, points, bend_radius, system_pressure_bar,
  safety, flow_lpm, line)`; `points` run between the two hose ends inside the ferrules.
  `__checks__`: bend radius, rating, velocity.
- **Cylinder**: `ISO6020Cylinder(bore, rod, stroke, stroke_position, mounting)`; interfaces
  `rod_end`, `port_cap`, `port_head` (BSPP EE), `pin` (MP1/MP3) or `mount` (ME5/MS2).
  `forces` = push / pull; buckling via `rod_end="pivot" | "free" | "guided"`.
- **Valves**: `ManifoldBlock(size, stations, port_type)` exposes `seat_1..n`, `port_P`,
  `port_T`, `port_A<k>`, `port_B<k>`; `Subplate`; `cut_iso4401_seat` for your own block.
- **Power unit**: `BellHousing(motor_frame, sae)` joins `ElectricMotorEnvelope(frame)` (IEC B5)
  and `GearPumpEnvelope(sae, displacement_cc)` (SAE J744); `ReservoirTank` seats them.
  Full example: `HydraulicPowerUnit`.

### Checks (`__checks__`, collected by `check()` / `show_dag(...)["checks"]`)

`hydraulics.pressure_rating`, `hydraulics.velocity` (suction 1.2, return 3, pressure 5 m/s),
`hydraulics.bend_radius`, `hydraulics.buckling`, `hydraulics.cylinder_pressure` (160 bar
ISO 6020-2, 250 bar ISO 6022).

### Errors

`UnknownSize` (lists valid sizes), `PortMismatch`, `TubeSizeMismatch`, `RoutingError`,
`StrokeError`, `BucklingError`, `PressureRatingError`; `connect` raises
`IncompatibleInterfaces` for a wrong port type / thread / system / size.
