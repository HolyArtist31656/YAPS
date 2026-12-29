---
description: One page per class, with every option and its default.
icon: terminal
---

# API Reference

Look up a class here. To learn YAPS from the start, begin with [Add YAPS to a robot project](../documentation/tutorials/getting-started.md).

## Robot and world

* [`RobotSimConfig`](robot-sim-config.md): Describes your robot.
* [`SwerveRobotSimConfig`](swerve-robot-sim-config.md): The same, starting with the swerve drive of the YAMS docs.
* [`TankRobotSimConfig`](tank-robot-sim-config.md): The same for a six-wheel tank drive, starting with the FIRST Kitbot.
* [`SimWorldConfig`](sim-world-config.md): Describes the field, other robots and game pieces.
* [`SimWorld`](sim-world.md): The running simulation.
* [`SimRobot`](sim-robot.md): One robot in it.
* [`SimGamePieces`](sim-game-pieces.md): The balls in it.
* [`RobotModel`](robot-model.md): Your own robot from an MJCF file.
* [`SwerveWheelPreset` and `LeadAcidBatteryPreset`](wheel-and-battery-presets.md): Wheels and batteries to choose from.

## WPILib connections

* [`SwerveDriveSim`](swerve-drive-sim.md): Drives the robot with your motor voltages.
* [`TankDriveSim`](tank-drive-sim.md): The same for a tank drive.
* [`MotorSimAdapter`](motor-sim-adapter.md): Connects one TalonFX or SPARK.
* [`MechanismSim` and `MechanismMotor`](mechanism-sim.md): Moves an elevator, arm or flywheel with your motor voltages.
* [`SparkSimHooks`](spark-sim-hooks.md): Connects SPARKs with REVLib `2027.0.0-beta-1` or newer.
* [`SimWorldTelemetry`](sim-world-telemetry.md): Topics for AdvantageScope.

## Fields

* [`FieldOrigin`](field-origin.md): Where field coordinates start, and which way X points.
* [`ArenaFieldConfig` and `RebuiltField`](arena-field-config.md): Ramps, funnels, nets, and the 2026 field.
* [`SeasonFieldProvider`](season-field-provider.md): Your own field pack.

## Other classes

* [Standalone models](standalone-models.md): Models and checks that you run yourself.
* [Deprecated API](deprecated-api.md): Older names and their replacements.
