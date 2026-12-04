# Documentation overview

Pick the guide that matches what you need right now.

## Tutorials (learn start to finish)

* [Getting started](tutorials/getting-started.md): Build `yaps-native`, configure a robot with `RobotSimulationConfig`, and run your first 150-second match check.
* [Drivetrain, battery, and thermal motors](tutorials/drivetrain-and-electrical.md): Model swerve tire slip on carpet, 2-RC battery sag, and brushless motor winding heat.
* [Game pieces and 3D shooting](tutorials/gamepieces-and-shooting.md): Simulate Hunt-Crossley foam contact, compliant intake rollers, and 3D backspin flight arcs.
* [3D sensors and AdvantageScope](tutorials/sensors-and-advantagescope.md): Add 3D tilted IMU gravity, AprilTag blur rejection, raycast time-of-flight, and AdvantageScope poses.

## How-to guides (solve one task fast)

* [Bake a season field pack in 48 hours](how-to/kickoff-field-pack.md): Turn a field JSON spec into a deterministic `.colbin` and `ServiceLoader` field pack.
* [Check sim-to-real parity](how-to/sim-to-real-parity.md): Score simulated channels against logged hardware telemetry using RMSE and peak-error thresholds.
* [Troubleshooting](how-to/troubleshooting.md): Fix native library paths, Java 25 FFM flags, Spotless wraps, and mirrored AdvantageScope poses.

## Understanding (how the engine works)

* [Physics architecture and verification](understanding/physics-architecture.md): See how MuJoCo 4.1.0, Java 25 FFM, and the 5-Tier Verification Pyramid fit together.
