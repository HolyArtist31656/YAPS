---
description: The NetworkTables topics of a world, and how to publish them somewhere else.
icon: chart-line
---

# SimWorldTelemetry and SimWorldTelemetryConfig

Most programs need only one line, `SimWorldConfig.withTelemetry("YAPS", TelemetryVerbosity.MID)`, and `world.updateTelemetry()` in every loop.

**Package:** `yaps.wpilib`. `TelemetryVerbosity` is in `yaps.core.telemetry`.

## Topics

A level includes all topics of the levels above it in this list.

**`LOW`**

* **`RobotPoseCenterRed`** (`Pose3d`): Your robot.
* **`BatteryVoltageVolts`** (`double`): Voltage of the battery.

**`MID`**

* **`RobotPosesCenterRed`** (`Pose3d[]`): All robots.
* **`NpcRobotPosesCenterRed`** (`Pose3d[]`): All robots except yours.
* **`GamePiecesCenterRed`** (`Pose3d[]`): Game pieces in play.
* **`ProjectilesCenterRed`** (`Pose3d[]`): Balls from `launchProjectile(...)`.
* **`RobotComponentPoses`** (`Pose3d[]`): Moving parts of a [custom robot](robot-model.md).
* **`SupplyCurrentAmps`** (`double`) and **`BrownedOut`** (`boolean`): Load on the battery.

**`HIGH`**

* **`FlexingFieldPanelsCenterRed`** (`Pose3d[]`), **`MaxPerimeterFlexMm`** and **`MaxFunnelFlexDeg`**: Bending walls and funnels.
* **`ActiveContacts`** and **`MujocoNativeActive`**: State of MuJoCo.
* **`PeakMotorTempCelsius`**: Hottest drive motor.
* **`SimulationTimeSeconds`**: Simulated time since the start.
* **`ImuAccelXMpsSq`**, **`ImuGyroXRadPerSec`**, and the same for Y and Z: What the IMU measures.

The ending of the pose topics depends on [`withFieldOrigin(...)`](field-origin.md):

* **`FieldOrigin.CENTER_RED`**: `RobotPoseCenterRed`, as in the list above. The default. Set AdvantageScope to **Center/Red**.
* **`FieldOrigin.BLUE`**: `RobotPoseBlueOrigin`, `GamePiecesBlueOrigin` and so on. Set AdvantageScope to **Blue Wall**.
* **`FieldOrigin.CENTER`**: `RobotPose`, without an ending.

`RobotComponentPoses` never has an ending, because its poses are relative to the robot.

## Units

Every number with a unit has the topic property `unit`, such as `"volts"`. AdvantageScope reads it, so graphs show the unit and can convert it. The names are the same as in YAMS.

* **`volts`**: `BatteryVoltageVolts`, and `BrownoutVoltageVolts` under `/Tuning/`.
* **`amps`**: `SupplyCurrentAmps`.
* **`celsius`**: `PeakMotorTempCelsius`.
* **`millimeters`**: `MaxPerimeterFlexMm`.
* **`degrees`**: `MaxFunnelFlexDeg`.
* **`seconds`**: `SimulationTimeSeconds`.
* **`meters_per_second_per_second`**: `ImuAccelXMpsSq`, and the same for Y and Z.
* **`radians_per_second`**: `ImuGyroXRadPerSec`, and the same for Y and Z.

`ActiveContacts` is a count and has no unit.

## Live tuning

Live tuning lets you change the physics from a dashboard while the simulation runs. It is off by default. Turn it on with `withLiveTuning(true)` and `TelemetryVerbosity.HIGH`. At a lower level, it logs a warning and does nothing.

The topics are under `NT:/Tuning/<tableName>/`, for example `NT:/Tuning/YAPS/`. They appear with the first `updateTelemetry()`.

* **`BrownoutVoltageVolts`** (`double`): Battery voltage at which the drive motors are cut off. `0` or more.
* **`CarpetFrictionScale`** (`double`): Grip of the wheels of all robots. `1.0` is the normal carpet, `0.5` is half the grip. From `0` to `2`. Game pieces roll as before.
* **`TunedRun`** (`boolean`): Turns `true` with the first value that differs from your config. It stays `true` until you create a new world, because your config alone no longer repeats the run.

Each `updateTelemetry()` reads the values, and the next `simIterate()` uses them. A value that is not allowed is replaced by the one in use. The console shows one warning for it, even if the dashboard keeps sending it.

A new world starts with the values of your config. Copy the ones you want to keep into your code.

In AdvantageScope, turn on tuning mode first. Then edit the fields under `NT:/Tuning`. The other topics have the property `mutable` set to `false`, so AdvantageScope 27 shows no edit box for them.

**After a restart**, AdvantageScope still sends the value in its box four times per second. YAPS ignores a value that arrives within 1 second of the connection or of a new world, and logs a warning. A different value works at once. To use the same value again, clear the box, wait a second and type it again.

**It does not work with** [`withDeterminismLock(true)`](sim-world-config.md#repeatable-runs). Creating the world then throws a `RobotSimConfigurationException`.

## SimWorldTelemetryConfig

Use it for live tuning, to publish a world twice, or to use another NetworkTables instance.

* **`new SimWorldTelemetryConfig()`**: The defaults below.
* **`withTableName(String)`**: Default `"YAPS"`.
* **`withTelemetryVerbosity(TelemetryVerbosity)`**: Default `MID`.
* **`withFieldOrigin(FieldOrigin)`**: `CENTER_RED`, `BLUE` or `CENTER`. Default `CENTER_RED`. It does not follow `SimWorldConfig.withFieldOrigin(...)`, so change both together. See [`FieldOrigin`](field-origin.md).
* **`withGamePiecePeriod(Time)`**: Shortest time between two updates of the game pieces. Default `20 ms`.
* **`withLiveTuning(boolean)`**: Lets a dashboard change the physics. Default `false`. See [Live tuning](#live-tuning).
* **`withNetworkTableInstance(NetworkTableInstance)`**: Default: the instance of your robot program.

Each option has a getter, such as `getTableName()` and `isLiveTuning()`.

## SimWorldTelemetry

* **`new SimWorldTelemetry(SimWorldTelemetryConfig)`**: Creates the topics. Pass it to `SimWorldConfig.withTelemetrySink(...)`.

## SimWorldTelemetrySink

An interface in `yaps.core.telemetry`. Write your own to send values to another logger.

* **`publish(SimWorld)`**: The only method you have to write. `updateTelemetry()` calls it.
* **`isLiveTuning()`**: Return `true` if your sink changes the world. Default `false`.
* **`close()`**: The world calls it when it closes. Does nothing by default.

## Example

```java
SimWorldConfig worldConfig =
    new SimWorldConfig(robotConfig)
        .withTelemetrySink(
            new SimWorldTelemetry(
                new SimWorldTelemetryConfig()
                    .withTableName("Practice")
                    .withTelemetryVerbosity(TelemetryVerbosity.HIGH)
                    .withLiveTuning(true)));
```
