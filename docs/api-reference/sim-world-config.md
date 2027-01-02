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
* **`withAerodynamics(AerodynamicsMode)`**: How [spin bends the flight](../documentation/understanding/ball-flight-and-contact.md#spin-bends-the-path). `LINEAR_MAGNUS` fits shots with up to about `75 rad/s` of backspin. `SATURATING_NATHAN` also fits faster spin. Default `LINEAR_MAGNUS`.

## Field

* **`withSeasonField(String)`**: A field pack by name. `"rebuilt"` is the 2026 field with everything on it.
* **`withSeasonField(SeasonFieldProvider)`**: A field pack object of your own. See [`SeasonFieldProvider`](season-field-provider.md).
* **`withField(ArenaFieldConfig)`**: [Bending walls, ramps, funnels and nets](arena-field-config.md). They replace those of the season field.
* **`withObstacles(FieldObstacle...)`**: More boxes that do not move, in addition to those of the season field.

## MuJoCo

* **`withNativeRequired(boolean)`**: `true` throws an `IllegalStateException` when MuJoCo is missing. Use it in tests that need collisions. Default `false`.
* **`withHeadless(boolean)`**: `true` runs without MuJoCo on purpose. Default `false`.

In a headless world, only robot `0` moves, on a flat carpet without end. Nothing collides, nothing tips, and game pieces stay where you put them.

## Repeatable runs

* **`withDeterminismLock(boolean)`**: `true` keeps the physics as configured while the world runs. Use it in tests and replays that have to give the same result every time. Default `false`.

With the lock on:

* Creating a world with [live tuning](sim-world-telemetry.md#live-tuning) throws a `RobotSimConfigurationException`.
* `SimWorld.setBrownoutVoltage(...)` and `setCarpetFrictionScale(...)` throw an `IllegalStateException`.

## Custom robots

A [custom robot](robot-model.md) works on every field, with game pieces and `withObstacles(...)`. With these options, creating the world throws a `RobotSimConfigurationException`:

* **`withRobotCount(...)` above `1`**: The custom robot has to be the only robot.
* **`withHeadless(true)`**: MuJoCo has to simulate the joints.

## Telemetry

* **`withTelemetry(String tableName, TelemetryVerbosity)`**: Publishes to NetworkTables. Default: off. See [the topics](sim-world-telemetry.md#topics).
* **`withFieldOrigin(FieldOrigin)`**: Origin of the published poses, and of all poses and velocities that you exchange with the world: `CENTER_RED`, `BLUE` or `CENTER`. Default `CENTER_RED`, as in WPILib 2027. See [`FieldOrigin`](field-origin.md).
* **`withGamePiecePeriod(Time)`**: Shortest time between two updates of the game piece poses. Default `20 ms`.
* **`withTelemetrySink(SimWorldTelemetrySink)`**: Sends each update to your own code too. Live tuning needs it, with a [`SimWorldTelemetry`](sim-world-telemetry.md#example).

## Getters

`getRobotConfig()`, `getRobotCount()`, `getGamePieceCount()`, `getGamePieceRadius()`, `getGamePieceMass()`, `getAerodynamics()`, `getSeasonField()`, `getFieldObstacles()`, `getFieldOrigin()`, `getGamePiecePeriod()`, `isHeadless()`, `isNativeRequired()` and `isDeterminismLocked()` return the values.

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
