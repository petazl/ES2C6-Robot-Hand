# ES2C6 arm reconstruction package

This package reconstructs the motion model that was missing from the supplied
AP214 STEP and makes the result usable in Fusion 360 and MATLAB R2026b. It does
not alter the source design geometry.

## What is here

| File | Purpose |
| --- | --- |
| `cad/Arm_Assembly_FEA.step` | Verified copy of the source AP214 geometry, in millimetres. SHA-256: `0343BDF6F70131F49BCF87D2FD1A2D91FA71AFDE36C9E2364DBBD8C89D5FA3A2`. |
| `cad/arm_joint_manifest.json` | Source-of-truth names, links, inferred joints, limits, confidence, and open checks. |
| `cad/fusion360/Rebuild_ES2C6_Arm.py` | Fusion 360 script. It imports the STEP, finds the mating cylinder axes, creates native as-built joints J0–J3, then exports `ES2C6_Arm_Articulated.f3d` and an FEA STEP snapshot. |
| `simscape/ES2C6_arm_kinematics.urdf` | R2026b importable multibody tree with the four arm joints and three firmware limits. |
| `simscape/build_es2c6_simscape.m` | Creates `ES2C6_Arm_Simscape.slx` from the URDF and runs the control regression checks. |
| `simscape/es2c6_firmware_control.m` | Firmware-equivalent controller port of `main.ino`. |
| `simscape/run_es2c6_virtual_test.m` | Deterministic control-level tests. |
| `source_input/` | Unchanged copies of all four provided inputs. |

## Important: STEP versus a native assembly

STEP preserves component geometry, names, placements, colours and the AP214
assembly hierarchy. It does **not** preserve Fusion joints, Fusion motion
limits, SolidWorks mates, timeline history, servo relationships, or controller
logic. Opening the delivered STEP in Fusion or SolidWorks therefore cannot by
itself recreate an articulated assembly.

The Fusion script makes the native result instead. It deliberately refuses to
export if the closest cylindrical pivot pair is not within 0.3 mm, and writes
its selected faces, axes and alternatives to `cad/fusion_output/rebuild_report.json`.
That safeguard is intentional: a physically plausible but wrong rotation axis
would invalidate both interference checks and FEA boundary conditions.

## Reconstructed joint table

| Joint | Native relationship | Firmware evidence | Limit used | Confidence |
| --- | --- | --- | --- | --- |
| J0 base yaw | `Yaw_Stator:1` → `Yaw_Rotor:1` | FS90R continuous servo on D4 | continuous; no angular hard stop asserted | medium |
| J1 shoulder | `B1_Bracket_J1:1` → `B2_Link1:1` | SG90/POT1 on D5 | 20° to 150° | medium |
| J2 elbow | `B2_Link1:1` → `B3_Link2:1` | SG90/POT2 on D6 | 30° to 160° | medium |
| J3 wrist tilt | `B3_Link2:1` → `B4_Wrist_Mount NEW:1` | SG90/POT3 on D7 | 20° to 160° | medium |
| J4 gripper | internal Grabber Assembly mechanism | 12 V DC motor, force/range/time control | unknown | low |

The limits for J1–J3 are **servo command limits inherited from the firmware**.
They are not verified mechanical clearance limits. The base is an FS90R,
therefore the firmware has speed/direction control but no absolute base-angle
feedback; cable twist is the real practical limit.

## Create the native Fusion assembly

1. Keep the `arm_reconstruction` folder intact and open Fusion 360 in the
   Design workspace.
2. Open **Utilities → Scripts and Add-Ins**, add
   `cad/fusion360/Rebuild_ES2C6_Arm.py`, and run it.
3. The script imports `cad/Arm_Assembly_FEA.step`, grounds `Yaw_Stator:1`, and
   creates four native **As-Built Revolute Joints** at co-axial cylinder faces.
4. Inspect `cad/fusion_output/rebuild_report.json`. For every J0–J3, use
   **Preview Motion** through the full range and check clearances, horn clocking,
   and cable movement.
5. After the review passes, use the produced `.f3d` as the editable Fusion
   assembly. Use the produced STEP only for geometry exchange or FEA.

The script does not create a gripper jaw joint because the supplied files give
no jaw stroke, jaw mate, or hard-stop information. Measure open and closed jaw
positions, then add that prismatic/revolute mechanism manually.

### SolidWorks FEA route

Open `cad/Arm_Assembly_FEA.step` as an assembly, preserve separate bodies, and
recreate the four mates from `cad/arm_joint_manifest.json`. A Fusion `.f3d`
cannot become a native `.sldasm` with mates through STEP. For a structural FEA
study, use bonded/bolt/contact definitions as appropriate rather than motion
mates alone.

## Generate the MATLAB R2026b model

In MATLAB, with **Simulink**, **Simscape**, and **Simscape Multibody** licensed:

```matlab
cd('.../arm_reconstruction/simscape')
build_es2c6_simscape
```

This runs the firmware control regression test and generates
`generated/ES2C6_Arm_Simscape.slx`. R2026b imports URDF revolute limits into
Revolute Joint blocks, which is why this package uses a URDF rather than
pretending `smimport` accepts a STEP directly.

`es2c6_firmware_control` retains the Uno sketch behavior:

- joystick deadband and 1200–1800 µs FS90R command;
- 20 ms servo update, 120 degrees/s pot slew, and the 20–150/30–160/20–160°
  command ranges;
- 60 ms HC-SR04 polling and the 15 cm threshold;
- 25 ms button debounce; and
- READY/CLOSING/HOLDING/OPENING/WAIT_CLEAR gripper state transitions, including
  force stop, close timeout, timed reverse release, and three-clear-reading
  rearm.

Use J1–J3 position commands in an inverse-dynamics setup first: convert
degrees to radians, feed them through Simulink-PS Converters to the three joint
motion inputs, and enable torque sensing. For forward dynamics, replace the
motion prescriptions with torque inputs from a calibrated servo model. Treat
`baseVelocityCommand` as speed, not angle, and keep the gripper as a provisional
command-level model until its stroke is measured.

The URDF's link shapes, link lengths, masses, inertia values, damping and
friction are starting assumptions. Two 110 mm links are inferred from CAD
placement spacing; all masses/inertias are placeholders. Replace them with CAD
mass properties after materials, infill, electronics, fasteners, wiring and
payload are decided. The raw STEP remains the geometry reference.

## FEA checklist before trusting a result

1. Confirm each native joint axis and hard stop using the assembled model.
2. Assign actual material cards, including printed-part print orientation and
   infill assumptions if applicable.
3. Model bolts/pins/horns with realistic contacts, preload or bearing faces;
   do not bond every interface by default.
4. Define the mounting constraint and at least gravity, maximum payload, and
   worst-case horizontal-reach load cases.
5. Refine mesh at servo lugs, pin holes, sharp pocket transitions and link
   roots; check mesh convergence.
6. Treat servo torque, plastic strength, fastener rating, battery mass and
   gripper force as measured inputs, not values inferred here.

## Validation status

Validated in this environment:

- all four supplied files were read;
- the STEP is a 5,031,599-byte AP214 file in millimetres with a named nested
  assembly hierarchy (including `Yaw_Stator`, `Yaw_Rotor`, `B1_Bracket_J1`,
  `B2_Link1`, `B3_Link2`, `SER0063_J1/J2/J3`, horns, wrist mount and grabber);
- the wiring document, README and sketch agree on Uno pins D2–D11 and A0–A5;
- the firmware limits and gripper timing were translated into the MATLAB code;
- the JSON, URDF XML and Python source were parsed statically.

Not validated here:

- Fusion 360 execution, the automatic face selection, native F3D export, or
  collision preview (Fusion was unavailable);
- MATLAB/Simscape execution or `.slx` generation (MATLAB was unavailable);
- CAD mass properties, materials, servo calibration, hard stops, interference,
  gripper stroke, or any FEA results.
