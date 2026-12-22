# Changelog

All notable changes to `cadbuildr-robotics` are listed here. The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions
follow [Semantic Versioning](https://semver.org/).

## [0.1.0] - 2026-12-09

First release. `cadbuildr-robotics` has four parts:

- `cadbuildr.robotics` (the robotics library): hobby and bus servos, horns,
  brackets, gear and brushless motors, wheels, chassis plates, legs,
  grippers, sensor mounts, RC radio, robot assemblies and gaits, and the
  one-line 5 in `FPVQuad`.
- `cadbuildr.robotics.mechanisms`:
  linkages, cams, Geneva drives, planetary / compound / worm gear trains,
  rack and lead screw stages, belt drives, ratchets, flexures, coilovers, and
  the pure kinematics in `mechanisms.kinematics`. Wheels, cranks, pedals and
  bikes are in `cadbuildr-cycles`, not here.
- `cadbuildr.robotics.pneumatics`: ISO
  15552 / 6432 / 21287 cylinders, mountings and rod ends, push-in fittings and
  tubing, ISO 5599-1 valves, FRL units, Festo / SMC part numbers, force / air
  / buckling calculators.
- `cadbuildr.robotics.hydraulics`: SAE
  J1926 / ISO 6149 / ISO 1179 / NPTF ports, 24° cone / ORFS / JIC tube
  fittings, tube and hose assemblies, ISO 6020-2 cylinders, ISO 4401
  manifolds, power-unit pieces, pressure / velocity / buckling checks.

### Added

- Purchase data (`__bom__`) on `BusServo` (Feetech STS3215, Seeed) and
  `HobbyServo` (SG90, Adafruit); `CameraModule("Pi Zero camera OV5647")` row
  with its purchase data.
- `FeetechHorn("drive" | "idler")`: the STS3215 aluminium disc horns (20 mm,
  4 x 2.5 mm on a 14 mm circle).
- `BusServo("STS3215")`, measured on the Feetech case meshes: output axis
  12.5 mm from the case centre, case height 35.7; the output sits in a
  pocket, so a seated `FeetechHorn("drive")` face is 1.95 above the top face;
  a bottom pocket for the idler horn; `bus_1` / `bus_2` socket anchors, an
  `idler` anchor, and four 2.0 mm case screws through the full case height
  (`case_screw_1..4` on top, `case_screw_bottom_1..4` on the bottom face).
- `robotics.actuator`: the vendor-neutral rotary actuator contract (anchors
  `actuator_output`, revolute `ActuatorOutput` <-> `OutputSeat`, and
  `actuator_mount`, rigid `ActuatorMount` <-> `MountSeat`; `BoltCircle` (from
  `cadbuildr.stdlib.standards`, re-exported), `ActuatorSpec`, `actuator_spec`,
  `is_actuator`) and `FlangePlate`. `STS3215` and `DynamixelX330` implement
  it, so they swap with vendor joint actuators (`cadbuildr-vendor-myactuator`).
- `cadbuildr.robotics.STS3215` and `DynamixelX330`: servos modelled
  in the servo frame (output axis +Z through the origin, case toward −X) with
  `ENVELOPE`, `VARIANTS` and `DEFAULT_VARIANT`, for joint builders such as
  `cadbuildr-motion`.
- Library entry points `robotics`, `robotics.mechanisms`,
  `robotics.pneumatics` and `robotics.hydraulics`.

### Changed

- Item ids: `<sub>:<Class>` is now `robotics:<Class>` for the root and
  `robotics.<sub>:<Class>` for a sub-library (for example `mechanisms:FourBar`
  is `robotics.mechanisms:FourBar`). The ids are set explicitly, so they are
  the same in an installed wheel, a source tree and a web-archive load.

### Deprecated

- The imports `cadbuildr.mechanisms`, `cadbuildr.pneumatics` and
  `cadbuildr.hydraulics` point at the new modules (same module objects, a
  `DeprecationWarning`) and are removed in the next release.
