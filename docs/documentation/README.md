# Documentation overview

Pick the guide that matches what you need right now.

## Tutorials (learn start to finish)

* [Getting started](tutorials/getting-started.md): Add `YAPS.json` to a robot project or build `yaps-native` from source and configure `RobotSimulationConfig`.
* [WPILib swerve and YapsWorld runtime](tutorials/wpilib-swerve-and-runtime.md): Connect Phoenix 6, REVLib, or YASS swerve simulation states to `YapsWorld` and stream `Pose3d.struct` telemetry.
* [Drivetrain, battery, and thermal motors](tutorials/drivetrain-and-electrical.md): Model swerve tire slip on carpet, stator/supply current limits, 2-RC battery sag, and winding heat.
* [Game pieces and 3D shooting](tutorials/gamepieces-and-shooting.md): Simulate Hunt-Crossley contact, `flexcomp` deformable foam pieces, and 3D spinning flight arcs.
* [3D sensors and AdvantageScope](tutorials/sensors-and-advantagescope.md): Add tilted 3D IMU gravity, AprilTag blur rejection, raycast sensors, and AdvantageScope v27 `Pose3d.struct` topics.

## How-to guides (solve one task fast)

* [Run a 6-robot compliant arena](how-to/multi-robot-arena-and-compliant-field.md): Launch 6 colliding robots, 504 game pieces, 3D Bump ramps, and flexing Hub funnels at 500 Hz.
* [Bake a season field pack in 48 hours](how-to/kickoff-field-pack.md): Turn a field JSON spec into a deterministic `.colbin` collision asset and `ServiceLoader` pack.
* [Check sim-to-real parity](how-to/sim-to-real-parity.md): Verify SHA-256 repeatability, score hardware RMSE parity, and fit `kS`/`kV`/`kA` with `WpilogSysIdCalibrator`.
* [Troubleshooting](how-to/troubleshooting.md): Fix Windows DLL paths, Java 25 FFM flags, AdvantageScope v27 coordinate frames, and large `.wpilog` files.

## Understanding (how the engine works)

* [Physics architecture and verification](understanding/physics-architecture.md): See how MuJoCo 4.1.0, `mju_threadpool`, Java 25 FFM, and the 5-Tier Verification Pyramid fit together.
