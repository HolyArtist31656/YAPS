---
description: Describes the field, the other robots, the game pieces and the telemetry.
icon: sliders
---

# SimWorldConfig

Everything around your robot.

**Package:** `yaps.core.runtime`

**Used by:** [`SimWorld`](sim-world.md)

## Constructor

* **`new SimWorldConfig(RobotSimConfig)`**: One robot on open carpet, `16.54 m` by `8.21 m`, with four rigid walls.

## Robots and game pieces

* **`withRobotCount(int)`**: `1` to `6`. Robot `0` is yours. Default `1`.
* **`withGamePieceCount(int)`**: Number of game pieces. All of them start off the field. Default `0`.
* **`withGamePieceRadius(Distance)`** and **`withGamePieceMass(Mass)`**: By default, the game piece of the season field, or else a 2026 FUEL.

## Field

* **`withSeasonField(String)`**: A field pack by name. `"rebuilt"` is the 2026 field with everything on it.
* **`withSeasonField(SeasonFieldProvider)`**: A field pack object of your own. See [`SeasonFieldProvider`](season-field-provider.md).
* **`withField(ArenaFieldConfig)`**: [Bending walls, ramps, funnels and nets](arena-field-config.md). They replace those of the season field.
* **`withObstacles(FieldObstacle...)`**: More boxes that do not move, in addition to those of the season field.

## MuJoCo

* **`withNativeRequired(boolean)`**: `true` throws an `IllegalStateException` when MuJoCo is missing. Use it in tests that need collisions. Default `false`.
* **`withHeadless(boolean)`**: `true` runs without MuJoCo on purpose. Default `false`.

In a headless world, only robot `0` moves, on a flat carpet without end. Nothing collides, nothing tips, and game pieces stay where you put them.

## Telemetry

* **`withTelemetry(String tableName, TelemetryVerbosity)`**: Publishes to NetworkTables. Default: off. See [the topics](sim-world-telemetry.md#topics).
* **`withFieldOrigin(FieldOrigin)`**: Origin of the published poses, `BLUE` or `CENTER`. Default `BLUE`. See [Field origins](../documentation/understanding/sensors-and-advantagescope.md#field-origins).
* **`withGamePiecePeriod(Time)`**: Shortest time between two updates of the game piece poses. Default `20 ms`.
* **`withTelemetrySink(SimWorldTelemetrySink)`**: Sends each update to your own code too.

## Getters

`getRobotConfig()`, `getRobotCount()`, `getGamePieceCount()`, `getGamePieceRadius()`, `getGamePieceMass()`, `getSeasonField()`, `getFieldObstacles()`, `getFieldOrigin()`, `getGamePiecePeriod()`, `isHeadless()` and `isNativeRequired()` return the values.

`getFieldConfig()`, `getTelemetryName()`, `getTelemetryVerbosity()` and `getTelemetrySink()` return an `Optional`.

## Example

```java
SimWorldConfig worldConfig =
    new SimWorldConfig(robotConfig)
        .withSeasonField(RebuiltField.FIELD_ID)
        .withGamePieceCount(24)
        .withObstacles(FieldObstacle.standingOnCarpet("cart", 8.0, 2.0, 0.3, 0.5, 1.0))
        .withTelemetry("YAPS", TelemetryVerbosity.MID);
```
