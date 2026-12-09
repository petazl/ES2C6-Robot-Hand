# ES2C6 measured arm reconstruction

Use this file for the current deliverables. Extract the whole ZIP before opening
the model so that its relative geometry references resolve.

## Firmware revision

Both simulations use a MATLAB adaptation of `ES2C6-Robot-Hand/main/main.ino`
from local commit `139087e` (6 December 2026). The tested snapshot is
`source_input/repo/main.ino`. The older upload remains in `source_input/main.ino`.
Future firmware edits require another sync. Relaunch MATLAB after updating.
During the first second the simulation holds the CAD pose while the firmware
waits for power. It then samples all three pots and follows later changes at
45�/s. FT5320M commands span 500�2500 �s for 0�180�. These bench-test limits
do not establish physical clearance. The joystick centres at 1450 �s and
reaches 1200 �s left and 1750 �s right after clamping.

## Drive the arm live

On this PC, double-click `Open Arm Controller.cmd` in the project folder.
It uses the local portable Java runtime when available. The ZIP omits Java.
On another PC configure MATLAB R2026b with a supported Java runtime for
Multibody Explorer, then run `arm_controller` from this folder.
Simulink, Simscape and Simscape Multibody are required.

Wait for **Live** and arrange the panel alongside **Multibody Explorer – ES2C6_Live**.
Hold the base slider off centre to rotate. Release to stop. The three remaining
sliders set servo targets. Cmd shows the firmware command after slew limiting.
Centre arm controls stops yaw at its current heading and sets the pitch targets
to 90°. Stop ends the run. Start resets the simulation to its initial pose.

To test the gripper, keep force at zero, tick **Object within 10 cm**, then
raise force to 30 ADC within two simulated seconds. Look for **Holding**.
Press **Release**, untick the object and lower force to zero to return to Ready.
The object checkbox supplies an 800 µs echo or no echo. Release produces a
100 ms button press. The gripper readout shows commands only.

The live model samples virtual inputs every 5 ms using the same firmware
function as the demo. It requests 1× pacing. Simulation time can lag on a
busy PC. Each workspace log retains up to 20,000 samples. Close the panel
to stop the simulation. No Arduino connection is needed.

## Run the two-second demo in MATLAB R2026b

Open `start_arm.m` from the extracted folder and press **Run**. The script
opens the controlled model, runs the two-second example and leaves the results
in `armRun`. It requires Simulink, Simscape and Simscape Multibody.
To see the shoulder angle in degrees, enter the following in MATLAB.

```matlab
q = armRun.joint1_1;
plot(q.time,rad2deg(q.signals.values))
xlabel('Time (s)'), ylabel('Shoulder angle from CAD pose (deg)')
```

For the confirmed Makeblock 86502, the example supplies a virtual object
echo, then a force signal and a release-button press. The logged motor
commands are in `armRun.firmware.signals.values` (columns 5–7 give PWM,
direction and state). Edit `simscape/es2c6_inputs.m` to try another sequence.

## CAD

The reconstructed geometry is in `cad/reconstructed/Arm_reconstructed_geometry.step`.
It contains all 153 solid instances placed in the original assembly world frame.
The five group STEP files preserve individual solid bodies for material and
contact assignment. `assembly.json` records every component's group.

The STEP world coordinates are millimetres. The table records measured axes and the older CAD assumptions used by the
Fusion script. The current simulation uses the wider bench commands above.

| Joint | Axis point X, Y, Z (mm) | Positive axis | Original command range | Assumed CAD range |
|---|---|---|---|---|
| Base yaw | 104.95, 53.65, 132.59 | +Z | continuous speed | unlimited |
| Shoulder | 71.95, 53.65, 186.09 | +X | 20–150° | −70–60° |
| Elbow | 71.95, 60.31680711, 265.81172654 | +X | 30–160° | −60–70° |
| Wrist | 71.95, 0.55, 318.99 | +X | 20–160° | −70–70° |

The shoulder–elbow and elbow–wrist pivot distances are both 80 mm.
The pitch axes come from cylindrical horn surfaces #39548–39550.
The yaw axis is corroborated by stator and rotor cylindrical surfaces.
The original `Yaw_Rotor:1` is empty. The solid rotor is
`Yaw Rotor Top:1/Yaw_Rotor #1:1`.

The relative ranges assume that the supplied CAD pose corresponds to a 90°
servo command. Horn clocking and sign remain bench-calibration assumptions.
Fasteners follow the housing they appear to mount. Bearing balls are fixed
to the base for the rigid-body model. This grouping requires an assembly review.

In Fusion, add the folder `cad/fusion360/MeasuredArm` in Scripts and Add-Ins,
then run MeasuredArm. It imports the five groups, grounds the base and creates
four native as-built revolute joints using the measured axes. It exports F3D
and STEP in a timestamped `cad/fusion_output` folder. This script has been
syntax checked. Fusion execution and native export remain unverified.

For SolidWorks, import the original assembly STEP to retain its component
hierarchy, or the grouped STEP files as multibody parts. Recreate concentric
and axial constraints using the axis table and assign the relative limits.
STEP cannot retain native Fusion joints or SolidWorks mates. A STEP export is
a geometry snapshot at one pose.

## Simscape

The current model is `simscape/generated/ES2C6_Controlled.slx`.
The generator is `simscape/build_measured_arm.m`.
In MATLAB R2026b, add the simscape folder to the path, open the generated model,
and keep MATLAB's current folder at `simscape/generated` so the CAD references
resolve. Run `build_measured_arm` to regenerate and simulate.

`ES2C6_measured.urdf` places all five actual STEP shapes using measured axes.
The source input block reads editable joystick, three potentiometers, raw
force ADC, ultrasonic echo duration, and button state from `es2c6_inputs.m`.
The controller executes every 1 ms and retains the sketch's internal 20 ms
servo and 250 ms range schedules.

The four actuator interfaces use the controller's actual pulse outputs.
Pitch command zero is 1500 µs. Base speed is provisionally 1 rad/s at full
stick. A 30 ms second-order input filter supplies smooth motion and derivatives.
The joints prescribe ideal motion and calculate required torque. Saturation,
backlash and motor current require calibrated actuator models.

Joint logs are named `joint0_1` through `joint3_3`, where suffixes 1, 2, 3
mean angle, angular velocity and actuator torque. `firmware` logs the ten
controller outputs documented in `es2c6_controller_block.m`.

Link masses, inertias and centres of mass remain placeholders. Replace the
Inertia block values after assigning materials and measuring electronics,
fasteners, gripper and payload. FEA results require verified materials, mounting
constraints, contacts and load cases, plus mesh convergence.

In Model Explorer, edit the model workspace variables `payloadKg`,
`gripperMassKg` and `loadOffsetM`. Both added masses default to zero.
The offset defaults to [0.033 −0.08 0.05] m relative to the wrist pivot and
is an assumed load location. Gravity is [0 0 −9.80665] m/s².
The load is a lumped point mass. Replace it with measured mass properties
when the mass and centre of mass of the installed gripper are available.

## Makeblock 86502 gripper

The STEP contains the mounting parts only. Its misleadingly named
`Grabber Assembly` contains a lower base block. No jaw solids are present.

The owner identified the Makeblock 86502 from its product photograph. The product
documentation describes a 12 V N20 screw motor, self-locking fingers and four
M4 mounting holes. No verified downloadable CAD was found in the checked
sources. The similar Makeblock 86508 Mini Gripper is a different model.

Sources checked on 1 December 2026

- [DFRobot product documentation](https://www.dfrobot.com/product-1050.html)
- [Makeblock 86502 listing and photograph](https://www.rapidonline.com/makeblock-86502-robot-gripper-up-to-1-5kg-with-12v-motor-75-0703)
- [Manufacturer arm kit repository](https://github.com/Makeblock-official/Robotic-Arm-Add-On-Pack-For-Starter-Robot-Kit)

The gripper state, PWM and direction outputs are included in the controller.
Physical jaw motion and force/contact dynamics remain pending the matching
geometry and mechanism dimensions. The nominal published opening is approximately
65–67 mm across supplier listings. Measure the mounting
hole pattern, mass and centre of mass before incorporating it into FEA.

## Verification

The MATLAB controller matched a desktop-compiled replay of the local repository
sketch on all eight output channels for 20,293 time samples. Tests included
button bounce, startup opening, held release, force stop, timeout, accumulated
opening time, joystick boundaries and delayed control updates.
This validates sampled decisions. AVR timing, ADC noise, blocking echo reads
and physical servo performance still need hardware checks. The sketch uses
a 30 ms echo timeout. Simulated timeouts supply zero without stalling the loop.

KiCad exported the uploaded schematic successfully. Its actual netlist confirms
A0 force, A1/A2/A3 pots, A4/A5 joystick axes, D2/D3 driver, D4–D7 servos,
D8/D9 ultrasonic, D10 LED and D11 button. A5 remains unused in the firmware.

The STEP extraction checked all entity references and preserved 153 B-rep solid
instances. Simscape imported the measured URDF and saved the controlled model.
The four-joint controlled model completed a two-second simulation with finite
angle, angular velocity and actuator torque on all four joints. Mechanical
visualization was unavailable in the batch session. No FEA study was run.

R2026b import and signal-interface references

- [MathWorks URDF import](https://www.mathworks.com/help/sm/ug/urdf-import.html)
- [Joint actuation and sensing](https://www.mathworks.com/help/sm/ug/actuating-and-sensing-using-physical-signals.html)
