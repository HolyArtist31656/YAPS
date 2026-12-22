# Yet Another Physics Simulator (YAPS)

YAPS is an open-source, deterministic 3D physics engine built for FIRST Robotics Competition teams running SystemCore and Java 25.

It wraps [MuJoCo 4.1.0](https://github.com/google-deepmind/mujoco/releases) behind a zero-GC Java 25 Foreign Function and Memory (FFM) bridge, then layers FRC swerve tires, battery sag, motor heating, compliant field panels, 3D aerodynamics, and noisy sensors on top.

![YAPS layered physics architecture connecting robot code, yaps-core domain models, Java 25 FFM bridge, MuJoCo 4.1.0 native kernel, and AdvantageScope telemetry](.gitbook/assets/yaps-architecture-diagram.png)

## Why teams use YAPS

* **Zero-setup 4-OS vendordep**: Drop `YAPS.json` into `vendordeps/` and GradleRIO pulls `yaps_native` plus MuJoCo 4.1.0 binaries for Windows x64, macOS Universal, Linux x64, and Linux ARM64 automatically.
* **Full 6-robot and 504-game-piece arenas**: Run 6 colliding robots, 4 driveable 3D Bump ramps, flexing polycarbonate walls, hexagonal Hub funnels, and 504 game pieces at 500 Hz (1 kHz for a single robot) using MuJoCo's multi-threaded worker pool.
* **Electrical and thermal realism**: Couple stator and supply current limits, rotor back-EMF, 2-RC Peukert battery sag, brownout throttling, and brushless motor winding heat on every step.
* **AdvantageScope v27 ready**: Stream WPILib `Pose3d.struct` and `Pose3d[].struct` topics with compact game-piece striding (`withBlueOriginCompact(7)`) so full 160-second `.wpilog` files stay under 75 MiB.
* **Repeatability checks for CI**: `MatchReplayVerifier` runs a fixed sine duty-cycle profile through the battery, motor and IMU models and hashes the outputs with SHA-256. The same seed gives the same digest. It does not replay a full `YapsWorld` match.
* **Feedforward fitting**: `WpilogSysIdCalibrator` fits `kS`, `kV`, and `kA` to a list of time, voltage and velocity samples that you export from your log.

## Explore the site

* **Documentation**: Step-by-step tutorials, 6-robot compliant arena setup, 48-hour Kickoff field baking, SysId parity checks, and troubleshooting.
* **API Reference**: Every YAPS package, preset, builder method, and record signature formatted for quick phone lookup.
* **Changelog**: Complete release history from Phase 0 through `v0.9.6`.
