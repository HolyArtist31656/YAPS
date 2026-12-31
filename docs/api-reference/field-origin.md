---
description: Where field coordinates start, and which way X points.
icon: crosshairs
---

# FieldOrigin

The frame in which your robot code and YAPS exchange poses, velocities and spins.

**Package:** `yaps.core.field`

**Used by:** [`SimWorldConfig.withFieldOrigin(...)`](sim-world-config.md#telemetry), [`SimWorldTelemetryConfig`](sim-world-telemetry.md#simworldtelemetryconfig), and methods that return poses, such as [`SimWorld.getRobotPoses(...)`](sim-world.md)

## Values

* **`BLUE`**: The right-hand corner of the blue wall. X points to the red wall. WPILib used it up to 2026.
* **`CENTER_RED`**: The middle of the field. X points to the blue wall. WPILib 2027 uses it. **The default.**
* **`CENTER`**: The middle of the field. X points to the red wall. It is not turned, so it does not match **Center/Red** in AdvantageScope.

Z always points up. [Field origins](../documentation/understanding/sensors-and-advantagescope.md#field-origins) shows them in a picture.

## What it changes

[`SimWorldConfig.withFieldOrigin(...)`](sim-world-config.md#telemetry) sets the origin for everything your code exchanges with a world:

* Poses from `getSimPose()` and `getSimPose3d()`, and poses you give to `setSimPose(...)`.
* Velocities for `setFieldRelativeChassisSpeeds(...)`.
* Positions, velocities and spins for `launch(...)`, `place(...)` and `launchProjectile(...)`.
* Topics from `withTelemetry(...)`.

These stay the same:

* **Methods that take a `FieldOrigin`**: They use that one.
* **The field itself**: Obstacles, [`ArenaFieldConfig`](arena-field-config.md) and field packs are always measured from the blue corner.
* **Everything relative to the robot**: Module angles, the IMU and `getComponentPoses()`.
* **`getSnapshot()`**: `robotPoseBlueOrigin()` and `activeProjectiles()` are always from the blue corner.

## Convert from the blue corner

For a field of length `L` and width `W`, `CENTER_RED` turns everything by 180 degrees around the middle. The same formulas convert in both directions:

* **Position**: `x' = L/2 - x` and `y' = W/2 - y`. The height stays.
* **Heading**: Add 180 degrees.
* **Field-relative velocity and spin**: Change the sign of X and Y. Z and `omega` stay.

If your code still measures from the blue corner, choose `BLUE` in the config instead.

## Setting in AdvantageScope

For the 2026 field REBUILT in AdvantageScope 27, set **Coordinate System** to:

* **Blue Wall** for `BLUE`. The topics end in `BlueOrigin`.
* **Center/Red** for `CENTER_RED`. The topics end in `CenterRed`.

## Where the middle is

The middle is half of the field size, so the field matters:

* **`withSeasonField("rebuilt")`**: `8.27024 m` and `4.03479 m` from the blue corner. The AprilTag layout of WPILib for the welded field is `16.541 m` by `8.069 m`, so its middle differs by less than `0.4 mm`.
* **The default field**: `8.27 m` and `4.105 m`. It is `8.21 m` wide and not the 2026 field.
* **`withField(...)` with bending walls**: The middle between these walls.

## Example

```java
SimWorldConfig worldConfig =
    new SimWorldConfig(robotConfig)
        .withSeasonField(RebuiltField.FIELD_ID)
        .withFieldOrigin(FieldOrigin.BLUE) // Only for code that measures from the blue corner.
        .withTelemetry("YAPS", TelemetryVerbosity.MID);
```
