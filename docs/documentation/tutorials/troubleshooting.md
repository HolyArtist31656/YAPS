---
description: >-
  What to check when YAPS does not build, the robot does not move, or
  AdvantageScope shows it in the wrong place.
icon: screwdriver-wrench
---

# Troubleshooting

Find what you see, then work down its list. The first check is the most likely cause.

## It does not build

**`package yaps... does not exist`**

* The vendordep is missing. Install it as in [Add YAPS to a robot project](getting-started.md#install-the-vendordep).

**`Could not resolve yaps:yaps-core:0.11.0`**

* The computer is offline, or the network blocks the download. Build once on another network.
* An old `vendordeps/YAPS.json` is in the way. Delete it and install the vendordep again.

**A YAPS class or method is marked as deprecated**

* You copied code for the older API. It still works. The [migration guide](https://github.com/Yet-Another-Software-Suite/YAPS/blob/main/MIGRATION.md) shows the new form.

## It crashes when the simulation starts

**`IllegalStateException` that names MuJoCo**

* You called `withNativeRequired(true)`, and MuJoCo did not load. The next section lists the causes.

**`Cannot open library`, on Windows**

* The program did not start through WPILib. Use **WPILib: Simulate Robot Code** or `./gradlew run`. Both put `yaps_native.dll` and `mujoco.dll` where Windows finds them.

**`RobotSimConfigurationException`**

* One number in your `RobotSimConfig` makes no sense, such as a mass of zero. The message names the method to fix.

**A warning about restricted methods or native access**

* Java wants permission to load MuJoCo. Add `--enable-native-access=ALL-UNNAMED` as in [Allow Java to load MuJoCo](getting-started.md#allow-java-to-load-mujoco).

## The robot drives through everything

The console shows `YAPS runs WITHOUT MuJoCo`. YAPS then uses a flat carpet without end. This is called **headless** mode. Nothing collides, nothing tips, and game pieces stay where they are.

* Start with **WPILib: Simulate Robot Code** or `./gradlew run`. They unpack the library.
* Check that nothing in your code calls `withHeadless(true)`.
* Outside a robot project, pass the path yourself: `-Dyaps.native.library=<path to the library>`.

**Only one part of the field is not solid**

* Check that you selected the field with `withSeasonField(...)`. The default field is empty carpet.

## The robot does not move

* `simIterate()` does not run. Call it in `simulationPeriodic()`.
* The speeds are zero. Many robot programs send zero while the robot is disabled, so enable it.
* You drive with voltages, and they are all zero. Plot the voltage of one motor.
* `setFieldRelativeChassisSpeeds(...)` and `SwerveDriveSim` run in the same loop. The last call wins, so keep only one.

## The robot moves, but the encoders stay at zero

* You drive with chassis speeds. YAPS then runs the motors itself. Connect yours as in [How do I connect Phoenix 6 and REV motors?](../how-to/connect-phoenix-6-and-rev-motors.md)
* One adapter does not write to its simulated motor. Check the callback of the [`MotorSimAdapter`](../../api-reference/motor-sim-adapter.md).

## The robot drives forward but never sideways

* The module angles stay at zero. YAPS does not simulate steering motors. Pass the target angles to `withModuleAngles(...)`.

## One wheel pushes the wrong way

* The angles are from before `optimize(...)`. Pass the angles from after that call.
* The order is wrong. It is always front left, front right, back left, back right.

## AdvantageScope shows nothing

* `updateTelemetry()` does not run, or the config has no `withTelemetry("YAPS", ...)`.
* AdvantageScope is not connected. Choose **File**, **Connect to Simulator**.
* The topic needs a higher level. `LOW` publishes only the robot pose and the battery voltage. See the [list of topics](../../api-reference/sim-world-telemetry.md#topics).

## The robot is in the wrong place on the field

* **On the wrong half, or turned by 180 degrees**: Open the settings of AdvantageScope. Set **Coordinate System** to **Blue Wall** if your topics end in `BlueOrigin`, or to **Center/Red** if they end in `CenterRed`. [Simulated sensors and AdvantageScope frames](../understanding/sensors-and-advantagescope.md#field-origins) explains why.
* **Moved by half a field**: You publish with `FieldOrigin.CENTER`, which matches no setting of AdvantageScope. Remove `withFieldOrigin(...)`, and choose **Center/Red**.
* **The robot drives the wrong way, or poses in your code are turned by 180 degrees**: Your code measures from the blue corner, as in 2026. By default, `SimWorld` measures from the center of the field, with X toward the blue wall. Convert your numbers, or call `withFieldOrigin(FieldOrigin.BLUE)`. See [`FieldOrigin`](../../api-reference/field-origin.md#convert-from-the-blue-corner).
* **Your odometry and the simulation disagree from the start**: Give both the same start pose. Reset your odometry to it, and call `world.setSimPose(...)` once, at the start of autonomous or of a test. Do not call it for later resets or for vision, because it moves the simulated robot itself.

## The log file is very large

* Hundreds of balls make large logs. Publish them less often with `withGamePiecePeriod(Milliseconds.of(140))`.

## The simulation runs slowly

* Use fewer game pieces while you test driving. Without any, MuJoCo also has less to do.
* Create one world, and not a new one in every loop.
