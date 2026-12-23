---
description: Where field coordinates start, and which way X points.
icon: crosshairs
---

# FieldOrigin

The frame of a pose on the field.

**Package:** `yaps.core.field`

**Used by:** [`SimWorldConfig.withFieldOrigin(...)`](sim-world-config.md#telemetry), [`SimWorldTelemetryConfig`](sim-world-telemetry.md#simworldtelemetryconfig), and methods that return poses, such as [`SimWorld.getRobotPoses(...)`](sim-world.md)

## Values

* **`BLUE`**: The right-hand corner of the blue wall. X points to the red wall. The default for telemetry.
* **`CENTER_RED`**: The middle of the field. X points to the blue wall. WPILib 2027 uses it.
* **`CENTER`**: The middle of the field. X points to the red wall. It is not turned, so it does not match **Center/Red** in AdvantageScope.

Z always points up. [Field origins](../documentation/understanding/sensors-and-advantagescope.md#field-origins) shows them in a picture.

## Setting in AdvantageScope

For the 2026 field REBUILT in AdvantageScope 27, set **Coordinate System** to:

* **Blue Wall** for `BLUE`. The topics end in `BlueOrigin`.
* **Center/Red** for `CENTER_RED`. The topics end in `CenterRed`.

## Where the middle is

The middle is half of the field size, so the field matters:

* **`withSeasonField("rebuilt")`**: `8.27 m` and `4.035 m` from the blue corner. The AprilTag layout of WPILib for the welded field is `16.541 m` by `8.069 m`, so its middle differs by `0.5 mm`.
* **The default field**: `8.27 m` and `4.105 m`. It is `8.21 m` wide and not the 2026 field.
* **`withField(...)` with bending walls**: The middle between these walls.

## Example

```java
SimWorldConfig worldConfig =
    new SimWorldConfig(robotConfig)
        .withSeasonField(RebuiltField.FIELD_ID)
        .withFieldOrigin(FieldOrigin.CENTER_RED)
        .withTelemetry("YAPS", TelemetryVerbosity.MID);
```
