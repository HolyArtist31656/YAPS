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

* **`RobotPoseBlueOrigin`** (`Pose3d`): Your robot.
* **`BatteryVoltageVolts`** (`double`): Voltage of the battery.

**`MID`**

* **`RobotPosesBlueOrigin`** (`Pose3d[]`): All robots.
* **`NpcRobotPosesBlueOrigin`** (`Pose3d[]`): All robots except yours.
* **`GamePiecesBlueOrigin`** (`Pose3d[]`): Game pieces in play.
* **`ProjectilesBlueOrigin`** (`Pose3d[]`): Balls from `launchProjectile(...)`.
* **`RobotComponentPoses`** (`Pose3d[]`): Moving parts of a [custom robot](robot-model.md).
* **`SupplyCurrentAmps`** (`double`) and **`BrownedOut`** (`boolean`): Load on the battery.

**`HIGH`**

* **`FlexingFieldPanelsBlueOrigin`** (`Pose3d[]`), **`MaxPerimeterFlexMm`** and **`MaxFunnelFlexDeg`**: Bending walls and funnels.
* **`ActiveContacts`** and **`MujocoNativeActive`**: State of MuJoCo.
* **`PeakMotorTempCelsius`**: Hottest drive motor.
* **`ImuAccelXMpsSq`**, **`ImuGyroXRadPerSec`**, and the same for Y and Z: What the IMU measures.

With `FieldOrigin.CENTER`, the ending `BlueOrigin` is missing. `RobotComponentPoses` never has it, because its poses are relative to the robot.

## SimWorldTelemetryConfig

Use it to publish a world twice, or to another NetworkTables instance.

* **`new SimWorldTelemetryConfig()`**: The defaults below.
* **`withTableName(String)`**: Default `"YAPS"`.
* **`withTelemetryVerbosity(TelemetryVerbosity)`**: Default `MID`.
* **`withFieldOrigin(FieldOrigin)`**: Default `BLUE`.
* **`withGamePiecePeriod(Time)`**: Shortest time between two updates of the game pieces. Default `20 ms`.
* **`withNetworkTableInstance(NetworkTableInstance)`**: Default: the instance of your robot program.

Each option has a getter with the same name.

## SimWorldTelemetry

* **`new SimWorldTelemetry(SimWorldTelemetryConfig)`**: Creates the topics. Pass it to `SimWorldConfig.withTelemetrySink(...)`.

## SimWorldTelemetrySink

An interface in `yaps.core.telemetry` with one method, `publish(SimWorld)`. Write your own to send values to another logger. `updateTelemetry()` calls it.

## Example

```java
SimWorldConfig worldConfig =
    new SimWorldConfig(robotConfig)
        .withTelemetrySink(
            new SimWorldTelemetry(
                new SimWorldTelemetryConfig()
                    .withTableName("Practice")
                    .withTelemetryVerbosity(TelemetryVerbosity.HIGH)));
```
