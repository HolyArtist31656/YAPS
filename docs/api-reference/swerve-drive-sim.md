---
description: Drives the simulated robot from the four motor voltages of your swerve code.
icon: arrows-up-down-left-right
---

# SwerveDriveSim

Reads the voltages of your four drive motors, steps the world, and sends the motion back to your encoders.

**Package:** `yaps.wpilib`

[How do I connect Phoenix 6 and REV motors?](../documentation/how-to/connect-phoenix-6-and-rev-motors.md) has complete classes for both vendors.

## Constructor

* **`new SwerveDriveSim(SimWorld, frontLeft, frontRight, backLeft, backRight)`**: Connects four [`MotorSimAdapter`](motor-sim-adapter.md) objects to robot `0`.

If the same adapters are in `RobotSimConfig.withDriveAdapters(...)`, the order must match. Otherwise, the constructor throws an `IllegalArgumentException`.

## Methods

* **`withModuleAngles(...)`**: Four suppliers of a `Rotation2d`, read at every step. Zero is forward, and counter-clockwise is positive.
* **`setModuleAngles(...)`**: Four fixed angles, until the next call. Suppliers win if you use both.
* **`withBatteryVoltageConsumer(Consumer<Voltage>)`**: Receives the battery voltage after every step.
* **`simIterate()`**: Reads the voltages and angles, advances the world by 20 ms, and updates the motors. It calls `world.simIterate()` itself, so do not call that too.

YAPS does not simulate steering motors. The wheels turn to their angles at once.

## Example

```java
SwerveDriveSim swerveSim =
    new SwerveDriveSim(world, frontLeft, frontRight, backLeft, backRight)
        .withModuleAngles(
            () -> targets[0].angle, () -> targets[1].angle,
            () -> targets[2].angle, () -> targets[3].angle);

// Every 20 ms:
swerveSim.simIterate();
world.updateTelemetry();
```
