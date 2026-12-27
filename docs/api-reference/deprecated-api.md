---
description: Older classes that still work, and what replaces each of them.
icon: box-archive
---

# Deprecated API

These classes are from `v0.9.x`. They still work and run the same physics. No date is set for removing them. Use the replacement in new code.

The [migration guide](https://github.com/Yet-Another-Software-Suite/YAPS/blob/main/MIGRATION.md) shows code before and after, and lists every renamed method.

## Robot and world

* **`YapsWorld`**: Now [`SimWorld`](sim-world.md), [`SimRobot`](sim-robot.md) and [`SimGamePieces`](sim-game-pieces.md).
* **`RobotSimulationConfig`** and its `builder()`: Now [`RobotSimConfig`](robot-sim-config.md).
* **`DrivetrainVendorProfile`**: Now `RobotSimConfig.withCanBus(...)`.
* **`SimulationWorldConfig`**: Now [`PhysicsKernelConfig`](standalone-models.md#direct-access-to-mujoco).

## Field

* **`ArenaFieldSpec`**, with `PerimeterSpec`, `BumpRamp` and `HubFunnel`: Now [`ArenaFieldConfig`](arena-field-config.md).
* **`YapsWorld.ArenaObstacle`**: Now [`FieldObstacle`](season-field-provider.md#fieldobstacle).

## WPILib adapters

These are in `yaps.adapters.wpilib`. The new package is `yaps.wpilib`.

* **`WpilibSwerveSimBridge`**: Now [`SwerveDriveSim`](swerve-drive-sim.md).
* **`WpilibMotorControllerAdapter`**: Now [`MotorSimAdapter`](motor-sim-adapter.md).
* **`YapsAdvantageScopeTelemetry`**: Now `SimWorldConfig.withTelemetry(...)`. The [topics](sim-world-telemetry.md#topics) keep their names.
* **`YapsMeasureAdapter`** and **`YapsNativeLoader`**: Not needed. `SimWorld` uses WPILib units and finds the library itself.

## Checks and presets

* **`MatchReplayVerifier`**: Now [`ElectricalDeterminismCheck`](standalone-models.md#electricaldeterminismcheck). It never replayed a match.
* **`WpilogSysIdCalibrator`**: Now [`SysIdFeedforwardFitter`](standalone-models.md#sysidfeedforwardfitter). It never opened a `.wpilog` file.
* **`SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM`**: Now `BILLET_BLUE_NITRILE_PULL_TESTED`.
* **`GamePieceVariationSpec.rebuiltProductionAndAging()`**: Now `foamBallProductionAndAging()`.

## Two differences to know

* **Heights**: `YapsWorld` reports the built-in robot `0.15 m` above the carpet. `SimWorld.getSimPose3d()` reports `0`.
* **Wheel radius**: `RobotSimConfig.withWheel(...)` also sets the radius. The old builder kept 4 in until you called `withWheelRadiusMeters(...)`.
