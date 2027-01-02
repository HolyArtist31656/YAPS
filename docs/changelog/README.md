---
description: What changed in YAPS, newest first.
icon: clock-rotate-left
---

# Changelog

What changed in YAPS, newest first. Numbers like `v0.9.6` are development milestones. Before `0.11.0`, the download always had the version `0.1.0-SNAPSHOT`.

## Upcoming changes

* `TankRobotSimConfig` simulates a tank drive with six wheels and a lower middle pair, starting with the drive base of the FIRST Kitbot. `TankDriveSim` connects its left and right motors. It drives over ramps on all six wheels. How hard the wheels are is a guess, so turning speeds are too. See [TankRobotSimConfig](../api-reference/tank-robot-sim-config.md).
* `FieldPartMjcf` writes bars, boxes and hinged parts, such as a door, for the MJCF of your own field pack. See [FieldPartMjcf](../api-reference/field-part-mjcf.md).
* `./gradlew runTeaserScenarios` simulates four showcase scenes in MuJoCo without a window, and `TeaserCaptureWriter` saves them for an offline renderer. See [Build from source](../documentation/contributing/build-from-source.md#capture-the-showcase-scenes).
* YAPS stops with a clear message if the JAR and the native library belong to different versions. Before, it did not notice.
* `SimWorldConfig.withAerodynamics(AerodynamicsMode.SATURATING_NATHAN)` lets the lift of a spinning ball level off, for shooters with more than about 75 rad/s of backspin. The default does not change. See [Ball flight](../documentation/understanding/ball-flight-and-contact.md#spin-bends-the-path).
* `SimGamePieces.getOrientedPoses(...)` returns the game pieces with their rotation. `getPoses(...)` still leaves it out.

## 0.12.0

Custom robots on every field, mechanisms that run on your motor voltages, and steel rungs to climb on the 2026 Towers.

* The version is now `0.12.0`. The download of `0.11.0` was built again on December 30, 2026, so two computers with `0.11.0` can have different code. Install the vendordep again to get the same code everywhere. From now on, a published version is never built again, and older versions stay available for download.

**Record stored results again.** The battery empties more slowly for every robot. On `withSeasonField("rebuilt")`, the Bumps, the grip on them, the Towers and the field size changed too.

### Custom robots and mechanisms

* Custom robots work on every field. `withRobotModel(...)` can be used with `withField(...)` and `withSeasonField("rebuilt")`. It still has to be the only robot, and it still needs MuJoCo. (#82)
* A custom robot that starts, or is moved with `setSimPose(...)`, more than 2 cm inside a wall, an obstacle or a ramp gives a `RobotSimConfigurationException` with the name of that part. Before, MuJoCo could throw the robot several meters into the air. The built-in chassis is not checked. (#82)
* `MechanismMotor` and `RobotSimConfig.withMechanisms(...)` move the mechanisms of a custom robot with the voltage of your motor controllers, and drain the battery. `RobotSimConfig.withStepListener(...)` runs your code after every 1 ms step. See [`MechanismSim`](../api-reference/mechanism-sim.md). (#78)

### Field

* The Bumps of the 2026 field are HDPE plastic, as in section 5.5 of the game manual. They were carpeted plywood before. FUEL slides on them more easily and bounces a little differently, so results on `withSeasonField("rebuilt")` change. (#80)
* Wheels grip a `FieldRamp` according to its material. On `HDPE` they keep 0.42 of their carpet grip, and on all other materials all of it, as before. The 0.42 is an estimate from secondhand numbers, not measured for YAPS. See [FieldRamp](../api-reference/arena-field-config.md#fieldramp). (#81)
* The Towers of the 2026 field end `1.14 m` from the alliance wall, as in YAECE. Before, the boxes went from `0.90 m` to `1.45 m`, so robots stopped `0.31 m` too early. The boxes now start at the wall, and are `1.25 m` wide instead of `0.97 m`. Results on `withSeasonField("rebuilt")` change.
* The Towers of the 2026 field are `0.29 m` off the middle of the alliance wall, where the AprilTag table of FIRST has them. The blue one moved to `y = 3.746 m` and the red one to `y = 4.324 m`. Before, both were in the middle, at `4.035 m`. If your simulated robot lines up with a Tower, update that pose.
* `ClimbDetail.HIGH_FIDELITY` gives the 2026 Towers round steel rungs that a custom robot can hang from. The solid box stays the default. See [ClimbDetail](../api-reference/arena-field-config.md#climbdetail).
* `RebuiltField.FIELD_LENGTH` and `FIELD_WIDTH` are `16.54048 m` and `8.06958 m`, the exact values of the game manual. They were rounded to `16.54 m` and `8.07 m`. Poses measured from the center of the field move by less than 1 mm.
* New materials `STEEL` and `CHAIN` in `FieldMaterialPreset` and `SurfaceMaterial`, for parts that robots hang from. Their contact is stiffer than that of the other materials. The friction of `CHAIN` is a guess. Only the new `ClimbDetail.HIGH_FIDELITY` Towers use them. See [FieldMaterialPreset](../api-reference/arena-field-config.md#fieldmaterialpreset). (#86)
* The guide for season fields shows how to add a bar, a chain and a door, with a simple robot that climbs them. See [How do I add a new season field?](../documentation/how-to/kickoff-field-pack.md#add-a-bar-a-chain-and-a-door). (#87)

### Battery

* Battery charge: `LeadAcidBatteryModel` now counts the ampere-hours that were drawn. Before, hard acceleration at 285 A emptied the battery about 4.5 times too fast, so its voltage stayed too low for the rest of the match. The batteries also recover faster after a load, and `COMPETITION` is fitted to real match logs. (#83)

### Docs and CI

* The docs say that `setSimPose(...)` moves the simulated robot itself. Odometry and vision resets should not call it. (#85)
* CI follows the first tutorial in a new WPILib project, and starts macOS jobs again that never got a machine. (#79, #84)

## 0.11.0 (2026-12-26)

* Electrical model (#72): solve instantaneous DC-bus KCL equilibrium per 1 ms substep so multi-motor current draw and battery sag stay coupled.

Simulation results for the built-in chassis are the same as in `v0.9.6`, with three exceptions. Steering the modules in voltage mode is new, [field packs of your own](#changed) are now solid, and the simulated IMU noise can differ in the last digits.

The [migration guide](https://github.com/Yet-Another-Software-Suite/YAPS/blob/main/MIGRATION.md) shows how to move to the new classes.

### New docs and example

* The docs follow the structure of the YAMS docs: tutorials, how-to guides with a question as the title, explanations, and one reference page per class.
* A first tutorial that starts with an empty WPILib 2027 project and ends with a robot in AdvantageScope. See [Add YAPS to a robot project](../documentation/tutorials/getting-started.md).
* New guides for [Phoenix 6 and REV motors](../documentation/how-to/connect-phoenix-6-and-rev-motors.md) and for [custom CAD robots](../documentation/how-to/load-a-custom-cad-robot.md).
* The example [`swerve-sim`](https://github.com/Yet-Another-Software-Suite/YAPS/tree/main/examples/swerve-sim) replaces four code templates. CI compiles it and drives a lap with it.
* Four new diagrams as SVG. The older PNG plots are no longer used and were removed.
* The docs check also finds broken links and images, tutorials that are too long, and unsafe SVG files.
* **Corrected**: `FieldOrigin.CENTER` does not match the Center/Red origin of AdvantageScope. X and Y point the other way. Use the new default `FieldOrigin.CENTER_RED` with **Center/Red**, or `FieldOrigin.BLUE` with **Blue Wall**. See [Field origins](../documentation/understanding/sensors-and-advantagescope.md#field-origins).

### Added

* `FieldOrigin.CENTER_RED`, the field frame of WPILib 2027 and of **Center/Red** in AdvantageScope. The topics end in `CenterRed`. It is the default. See [`FieldOrigin`](../api-reference/field-origin.md).
* A new API in the style of YAMS: `RobotSimConfig`, `SimWorldConfig`, `SimWorld`, `SimRobot` and `SimGamePieces`. It takes and returns WPILib units and geometry. See the [API Reference](../api-reference/README.md).
* `SwerveRobotSimConfig`, a `RobotSimConfig` that starts with the swerve drive of the YAMS docs: NEO motors with a stator limit of 40 A. See [`SwerveRobotSimConfig`](../api-reference/swerve-robot-sim-config.md).
* `SparkSimHooks` connects the simulated SPARKs of REVLib `2027.0.0-beta-1` or newer. By default, the CAN bus is instant and the noise has a fixed seed. See [`SparkSimHooks`](../api-reference/spark-sim-hooks.md).
* `ArticulatedMechanismMjcfBuilder.buildRobotModel()` returns a `RobotModel` that stands on the carpet and drives. `buildMjcf()` is unchanged. See [`RobotModel`](../api-reference/robot-model.md#from-the-mechanism-builder).
* The package `yaps.wpilib` with `SimWorldTelemetry`, `SwerveDriveSim` and `MotorSimAdapter`.
* `SimWorldConfig.withSeasonField(...)` selects a season field pack by name, or takes your own `SeasonFieldProvider`. See [How do I add a new season field?](../documentation/how-to/kickoff-field-pack.md)
* The 2026 field is a field pack. `withSeasonField("rebuilt")` sets the field size, Towers, ramps, Hubs, nets and FUEL at once. Its parts are in `yaps.fieldpack.rebuilt.RebuiltField`.
* `ArenaFieldConfig` describes bending walls, ramps, scoring funnels and nets for any season. Field packs return one through `ArenaFieldProvider`.
* Field packs can bring moving parts, such as doors or loose game pieces of any shape. `SimWorld.getFieldParts()` returns, places and launches them. They also work with a custom robot.
* `SeasonFieldProvider.hasSolidWalls()`. A field pack that returns `false` brings its own walls.
* `SimWorldConfig.withObstacles(FieldObstacle...)`, and `FieldObstacle.standingOnCarpet(...)` for boxes on the floor.
* `SimWorld.getFieldManifest()` and `getCanBus()`, and `RobotSimConfig.withCanBus(...)`.
* `ElectricalDeterminismCheck`, `SysIdFeedforwardFitter`, `PhysicsKernelConfig` and `SwerveWheelPreset.BILLET_BLUE_NITRILE_PULL_TESTED`. These are new names for classes and values whose old names were misleading.
* `SimWorldConfig.withTelemetry(...)` publishes to NetworkTables without more code. `TelemetryVerbosity` selects how many topics exist.
* `SimWorld` logs a warning when it has to run without MuJoCo. `withNativeRequired(true)` turns that into an exception.
* Voltage-driven swerve can steer. `setDriveModuleInputs(...)` takes a voltage and an angle per module, and `setDriveModuleAngles(...)` steers robots whose voltages come from registered adapters. Before, all wheels pointed straight ahead.
* `WpilibSwerveSimBridge` accepts module angles through `withModuleAngles(...)` and `setModuleAngles(...)`.
* Hardware adapters can read the stator current of their module.
* Custom robots: `YapsWorld.create(config, nativeLibraryPath, robot)` loads a robot from its own MJCF file.
* Moving parts of custom robots in AdvantageScope: `SimWorldTelemetry` and `YapsAdvantageScopeTelemetry` publish `RobotComponentPoses`. `SimRobot.getComponentBodyNames()` and `getComponentPoses()` return the same data.
* Units in AdvantageScope: `SimWorldTelemetry` publishes the unit of each number as the topic property `unit`, with the same names as YAMS. See [Units](../api-reference/sim-world-telemetry.md#units).
* The topic `SimulationTimeSeconds` at `TelemetryVerbosity.HIGH`.
* Live tuning: `SimWorldTelemetryConfig.withLiveTuning(true)` lets a dashboard change the brownout voltage and the carpet grip under `NT:/Tuning/<tableName>/`. `TunedRun` shows that a run no longer matches its config. It is off by default. See [Live tuning](../api-reference/sim-world-telemetry.md#live-tuning).
* A new world keeps its config even if AdvantageScope still sends a value from before the restart. A value that is not allowed gives one warning instead of about three per second. See [Live tuning](../api-reference/sim-world-telemetry.md#live-tuning).
* AdvantageScope 27 shows an edit box only for the topics that can be tuned. All others have the topic property `mutable` set to `false`.
* `SimWorld.setBrownoutVoltage(...)`, `setCarpetFrictionScale(...)` and `isTunedRun()` do the same from code.
* `SimWorldConfig.withDeterminismLock(true)` refuses such changes, for tests and replays.
* Custom robots work with game pieces: `withRobotModel(...)` and `withGamePieceCount(...)` can be used together. Custom robots with other robots or on a field with ramps, funnels, nets or bending walls are still refused, and the exception now gives the reason.
* Gradle wrapper for Gradle 9.4.1. Contributors can run `./gradlew` without installing Gradle.
* A CI check for the docs and `YAPS.json`: `scripts/check-docs-and-vendordep.sh`.
* Checkstyle rules for descriptive parameter names and for Javadoc that only repeats a parameter name.

### Changed

* YAPS uses WPILib `2027.1-1.0-beta`.
* **Field poses start at the center of the field, with X toward the blue wall**, as in WPILib `2027.1-1.0-beta`. This applies to all poses, field-relative velocities and spins of `SimWorld`, `SimRobot`, `SimGamePieces` and `SimFieldParts`. Before, they started at the blue corner, with X toward the red wall. The simulated physics is the same. Call `SimWorldConfig.withFieldOrigin(FieldOrigin.BLUE)` to keep the old numbers. See [how to convert](../api-reference/field-origin.md#convert-from-the-blue-corner).
* `SimWorldConfig.withFieldOrigin(...)` now also applies to the methods of `SimWorld`, not only to telemetry.
* The pose topics end in `CenterRed` by default. They ended in `BlueOrigin` before, so drag them into your AdvantageScope layout again and set **Coordinate System** to **Center/Red**.
* Obstacles, `ArenaFieldConfig`, field packs, `getSnapshot()` and the deprecated `YapsWorld` classes still use the blue corner.
* `FieldOrigin.CENTER` is now in the middle between the bending walls of `withField(...)`. Before, the 2026 walls on the wider default field gave poses that were `0.07 m` off in Y. Worlds with `withSeasonField("rebuilt")` are the same as before.
* `YAPS.json` and the downloads moved to `https://yet-another-software-suite.github.io/YAPS/`. (#77)
* The swerve tutorial uses `CommandGamepad`. WPILib `2027.1-1.0-beta` no longer has `CommandNiDsXboxController`.
* Worlds load the obstacles and the MJCF elements of a season field pack. Before, they used only its size and carpet friction. This also applies to `YapsWorld`, so check that your own pack leaves the starting places of the robots free. The default field is still open carpet.
* `ElectricalDeterminismCheck` uses the current limits of your robot. `MatchReplayVerifier` keeps its fixed limits.
* `SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM.name()` returns `"billet_blue_nitrile_pull_tested"`. The grip is the same.
* `yaps-core` now depends on the Java libraries `wpiunits`, `wpimath` and `wpiutil` of WPILib. Robot projects already have them. It does not need their native libraries. `yaps-spi` still depends on the JDK only.

### Deprecated

These classes keep working and give the same results. There is no date for removing them.

* `YapsWorld` and `RobotSimulationConfig`.
* `ArenaFieldSpec` with its nested types, `YapsWorld.ArenaObstacle`, and the `SimWorldConfig` methods that use them.
* `MatchReplayVerifier`, `WpilogSysIdCalibrator`, `SimulationWorldConfig` and `DrivetrainVendorProfile`.
* `SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM` and `GamePieceVariationSpec.rebuiltProductionAndAging()`.
* `WpilibSwerveSimBridge`, `WpilibMotorControllerAdapter`, `YapsAdvantageScopeTelemetry`, `YapsMeasureAdapter` and `YapsNativeLoader` in `yaps.adapters.wpilib`.

### Fixed

* A step of more than 10 seconds is an error. A timestamp or a number of milliseconds given by mistake simulated for hours, and a very large value overflowed.
* `NativePhysicsBridge.open(...)` freed no native world if it failed after creating one, for example with a native library that is older than the Java code.
* `flexingFieldPanelPosesBlueOrigin()` and the flex readings are right for a field without bending walls.
* `WpilibSwerveSimBridge` sends rotor position, rotor velocity, bus voltage and simulation time to all four adapters. Before, encoders stayed at zero unless you also registered the adapters. It throws an exception if they are registered in a different module order.
* `YAPS.json` uses the WPILib 2027 key `wpilibVersion` with the value `2027.1-1`. It used `frcYear` before.
* The Phoenix 6 and REVLib tutorial code registers its motor adapters, so simulated encoders move. The REVLib code also calls `iterate(...)`, without which the applied output stays at zero.
* The REV examples set the 3 in wheel radius of `ANDYMARK_HIGRIP`. They simulated a 2 in radius before.

* `ElectricalDeterminismCheck` and `MatchReplayVerifier` are built to give the same hash on x86-64 and ARM64, such as Apple Silicon and SystemCore. The check and the IMU noise used `Math.sin`, `Math.cos` and `Math.log`, whose last digit may differ between CPUs. They now use `StrictMath` or plain arithmetic. Record stored hashes again.

### Corrected in the docs

These describe how the code already worked. Some older entries below repeat the wrong version.

* `YapsMeasureAdapter` caches immutable `Measure` objects. It is not allocation-free and does not use `MutableMeasure`.
* The 2D `setRobotPose(...)` keeps the robot's velocity.
* `MatchReplayVerifier` runs a sine duty-cycle profile through the battery, motor and IMU models. It does not replay a match.
* `WpilogSysIdCalibrator` takes a list of samples. It does not open `.wpilog` files.
* `pollFunnelCaptures(...)` also counts pieces that left the field, and reports alliances as `"BLUE"` and `"RED"`.
* `toBlueOriginPose3d(...)` and `toCenterOriginPose3d(...)` return the raw height of the robot origin, `0.150 m` above the carpet for the built-in chassis.
* Parked game pieces go to `z = +50.05 m`. The shelf below them is at `z = +49.85 m`.

## v0.9.6 (2026-12-22)

A physics accuracy release on MuJoCo 4.1.0, plus a macOS library that loads on any Mac. Simulated trajectories differ from `v0.9.5`, so record new replay hashes.

### Drivetrain

* Each wheel now has its own friction ellipse and its own share of the robot weight. Before, driving and turning at once could use about 1.7 times the grip the tires had.
* Drive force acts at the carpet, below the center of mass. A tall robot with grippy tread lifts its front wheels on a hard launch and can fall over. Set the height with `withCenterOfMassHeightMeters(...)` (default `0.154` m).
* Current limits and back-EMF also apply while braking. Braking charges the battery, so `totalSupplyCurrentAmps()` can be negative.
* Wheels lose their grip when they leave the carpet, for example when a robot rides up on FUEL.
* Hardware adapters map to modules in the order you register them: front left, front right, back left, back right.
* Fixed robots that jumped or flipped after a collision. Nearly frictionless bumper contacts sometimes kept the solver from converging. These contacts now have no friction.
* `YapsWorld` uses the friction of the configured wheel preset. Gear ratio, wheel radius and battery pack are now settings, and four treads have pull-test values.

### Game pieces and field

* FUEL bounce and rolling resistance are calibrated: 0.65 restitution on carpet, 0.50 between balls, and 0.95 m/s^2 rolling deceleration.
* Walls, Hub funnels and nets stop FUEL at up to 15 m/s.
* Added ellipsoid drag and Magnus lift, a `launchGamePiece(...)` overload with spin, and optional seeded variation between balls.

### Motors, battery and sensors

* Motor constants match WPILib `DCMotor`. Added `MINION` and `NEO_2`.
* Battery resistance rises as the pack empties. The default brownout voltage is 6.8 V everywhere.
* The IMU reads the real chassis rotation and acceleration, and `setRobotPose(...)` no longer causes a spike.
* Turret and arm limits are read as radians.

### Native library

* The macOS library is universal (arm64 and x86_64) and finds MuJoCo next to itself.
* A diverged solver now reports an error. MuJoCo used to reset the world silently.
* Poses and velocities match the reported time, and angular velocity always uses world axes.
* Added `NativePhysicsBridge.copyBodyState(...)`, which reads a body without creating objects.

### API changes

* `RobotSimulationConfig` has new record components. Create it with the builder.
* Robots start with their wheels on the carpet (`z = 0.15` m). Before, they dropped from `0.25` m.
* In headless worlds, `setDriveModuleVoltages(...)` moves the robot along its heading instead of always along field X.

### Pull requests

* **#46**: native tests that cannot run are reported as skipped.
* **#47**: macOS universal library.
* **#49**: solver errors, timing and velocity frames.
* **#50**: joint limits, IMU, wheel presets, motors and battery.
* **#51**: FUEL bounce, containment, flight and variation.
* **`feat/wheel-plane-weight-transfer-and-elliptic-cone`**: wheel loads, tipping, braking and the full-field stability tests.

## Wave 4: 504-Game-Piece Compliant Arena, Hexagonal Funnels & Multi-Threaded 500 Hz Solver

* **PR #44 (`v0.9.5`)**: Removed `<flag sleep="enable"/>` and `sleep="never"` to eliminate out-of-band `qpos`/`qvel` impulse launches under `mju_threadpool`, restored `Euler` + sparse Newton (`iterations="24"`), moved rolling damping onto the analytic `carpet` plane (`priority="1" condim="6"`) while keeping `condim="3"` on ball piles and elevating `parking_floor` (`z = +49.85 m`), widened swerve corner stance (`+/-0.32 m`, 20% corner mass) with smooth ground-contact wrench gating and zero-GC rotor back-EMF coupled holonomic drive, tuned `PerimeterSpec` flex (`<= 35 mm`) and normal-offset Bump ramp slabs, added `YapsAdvantageScopeTelemetry.withBlueOriginCompact(int)` (`< 75 MiB` 160 s `.wpilog`), and staged `mujoco.dll` / `libmujoco.so*` alongside `yaps_native.*` in CI.
* **PR #43 (`v0.9.4`)**: Added auto-sized MuJoCo 4.1.0 `mju_threadpool` worker pool (`clamp(cores / 2, 1, 8)` for `nbody > 16`) and true `500 Hz` (`0.002 s`) arena timestep in `YapsWorld.createArena`.
* **PR #42 (`v0.9.3`)**: Restored sparse Newton solver at `500 Hz` for rock-solid 55 kg robot contacts while keeping `0.42 m` full-bumper half-extents and `0.18` game-piece free-joint damping.
* **PR #40 & PR #41 (`v0.9.1` - `v0.9.2`)**: Added ungrouped `NpcRobotPoses` / `NpcRobotPosesBlueOrigin` telemetry, expanded robot collision boxes to full `0.84 m` (33 in) bumpers, and tuned Bump ramp roll-off.
* **PR #39 (`v0.9.0`)**: Upgraded Hub funnels to 6-panel hexagonal polycarbonate funnels (`12` panels total) with 12-degree angled lower decks, aligned perimeter walls to `8.07 m` field width, and measured `MaxFunnelFlexDeg` relative to tick-0 rest quaternions.
* **PR #37 & PR #38 (`v0.8.1` - `v0.8.2`)**: Floor-aligned NT4 robot `Pose3d` telemetry (`-0.150 m` wheel-bottom offset).
* **PR #36 (`v0.8.0`)**: Added `FieldMaterialPreset.NETTING`, compliant Hub backstop nets, and live 6-DoF flexing panel telemetry (`FlexingFieldPanelsBlueOrigin`, `MaxPerimeterFlexMm`, `MaxFunnelFlexDeg`).
* **PR #35 (`v0.7.0`)**: Added `FieldMaterialPreset`, `ArenaFieldSpec` (spring-damper flexing perimeter walls, 4 driveable 16.4-degree 3D Bump ramps, flexing polycarbonate Hub funnels), MuJoCo 4.1.0 fluid air drag, and `pollFunnelCaptures`.
* **PR #33 & PR #34 (`v0.6.0` - `v0.6.1`)**: Added `yaps_world_set_body_velocity` C99/FFM ABI, `YapsWorld.createArena` 6-robot + game-piece pool (`setGamePiecePose`, `launchGamePiece`, `parkGamePiece`), Blue-origin AdvantageScope telemetry, and carpet rolling friction.

## Waves 1 - 3: Production Ergonomics, 6-Robot Arena, Tendons & `flexcomp` Deformables

* **PR #32 (`v0.5.0`, Wave 3)**: Added `DeformableGamePieceMjcfBuilder` (MuJoCo 4.1.0 `<flexcomp type="grid">` discrete elasticity) and `WpilogSysIdCalibrator` OLS feedforward fitter.
* **PR #30 & PR #31 (`v0.4.0`, Wave 2)**: Added native 6-robot MuJoCo 4.1.0 arena (`createMultiRobot`) and `ArticulatedMechanismMjcfBuilder` (closed-form spatial pulley-idler tendons, turret, pivoting arm, and elliptic swerve contact cones).
* **PR #26 - PR #29 (`v0.3.0`, Wave 1)**: Added `withDriveCurrentLimits` and `withBrownoutVoltageVolts` throttling, `yaps_world_set_body_pose` (`setRobotPose` sync), `YapsAdvantageScopeTelemetry` (`Pose3d.struct` / `Pose3d[].struct`), zero-GC `YapsMeasureAdapter`, and 4-OS `yaps-native` + MuJoCo 4.1.0 `jniDependencies` bundling on GitHub Pages Maven.

## Post-Roadmap Runtime, Adapters & Docs

* **PR #24 (`v0.2.0`)**: Added GitHub Pages Maven publishing (`https://yet-another-software-suite.github.io/YAPS/maven/releases/`).
* **PR #23**: Added 4 FRC perimeter walls to `YapsWorld` and traction-limited `setHolonomicDriveTarget(vx, vy, omega)`.
* **PR #22**: Added Gradle `maven-publish` plugin across `yaps-spi`, `yaps-core`, and `yaps-adapters`.
* **PR #21 (`v0.1.1`)**: Added `yaps_world_set_body_wrench` (C99 ABI + MuJoCo `xfrc_applied`) and closed-loop swerve drive coupling verified at 134.9x realtime with bit-exact 150s SHA-256 determinism.
* **PR #20**: Documented `YapsWorld`, `YapsWorldSnapshot`, `yaps-adapters`, and `vendordep/YAPS.json` across GitBook Documentation, API Reference, and Changelog.
* **PR #19**: Added the `yaps-adapters` Gradle module (`WpilibMotorControllerAdapter`, `WpilibSwerveSimBridge`, `YapsNativeLoader`), registered `yaps-adapters` in `vendordep/YAPS.json`, and enabled MuJoCo 4.1.0 + `clang-tidy`/`cppcheck` in `.devcontainer/post-create.sh`.
* **PR #18**: Added unified `yaps.core.runtime.YapsWorld` and `YapsWorldSnapshot` facade wiring live MuJoCo 4.1.0 FFM, electrical, aerodynamics, and sensor telemetry (41/41 tests, 6/6 CI green).
* **PR #17**: Upgraded GitBook site to 4 spaces (`home`, `documentation`, `api-reference`, `changelog`) with phone-first formatting and 5 dark-theme physics diagrams.

## Phase 6: Docs, Templates, Codespace & Native Static Analysis

* **PR #16 (Gate G-05)**: Added `.clang-tidy`, `cppcheck`, and Python `field-baker` determinism tests to CI (6/6 CI jobs green, 11/11 gates complete).
* **PR #13 to PR #15**: Added `sshd` to `.devcontainer` for Termux `gh cs ssh` and configured GitBook Site Sync (`docs/gitbook-docs.yaml`).
* **PR #12 (M6.1, Gate G-06)**: Added Diataxis GitBook docs, 5 starter templates under `examples/`, 48-hour Kickoff runbook, and GitHub Codespaces `.devcontainer`.

## Phase 5: Fluent Config & Tier 4/5 Verification

* **PR #11 (M5.1, M5.2, Gates V-04 & V-05)**: Added YAMS-style `RobotSimulationConfig.Builder`, `DrivetrainVendorProfile`, 150-second `MatchReplayVerifier` SHA-256 gate, and `TelemetryParityEvaluator` RMSE parity harness.

## Phase 4: Field CAD Pipeline & Season Field SPI

* **PR #10 (M4.1, M4.2)**: Added deterministic Python `tools/field-baker` CLI, `SeasonFieldManifest`, `SeasonFieldProvider` SPI, `StandardArenaFieldProvider`, and `SeasonFieldRegistry`.

## Phase 3: Game Pieces, Aerodynamics & 3D Sensors

* **PR #9 (M3.3)**: Added `BodyFrameImuModel`, `AprilTagCameraModel`, `RaycastTimeOfFlightModel`, `VisualInertialOdometryModel`, and `AdvantageScopePoseBridge`.
* **PR #8 (M3.1, M3.2)**: Added `HuntCrossleyContactModel`, `CompliantIntakeRollerModel`, `UnilateralClimberCableModel`, `MorrisonDragModel`, and `ProjectileAerodynamicsModel`.

## Phase 2: Drivetrain, Electrical & Deterministic Bus

* **PR #7 (M2.3)**: Added `DeterministicCanBus`, `SubstepSimulationScheduler`, and `HardwareSimulationAdapter` SPI.
* **PR #6 (M2.2)**: Added 2-RC Peukert `LeadAcidBatteryModel`, `WireGauge`, SAE J553 `ThermalCircuitBreaker`, and `BrushlessMotorThermalModel`.
* **PR #5 (M2.1)**: Added `SwerveWheelPreset`, `AnisotropicFrictionCircleTireModel`, `DynamicLugreTireModel`, and `WeightTransferModel`.

## Phases 0 & 1: Governance, Java 25 FFM & Live MuJoCo 4.1.0

* **PR #3 & PR #4 (M1.1 to M1.3, Gates V-01 to V-03)**: Linked MuJoCo 4.1.0 across 4 OS runners, added `MjcfSceneBuilder`, analytical kinematics, energy conservation, convergence, and 1 kHz throughput tests.
* **PR #1 & PR #2 (M0.2, M0.3, Gates G-01 to G-04)**: Configured Java 25, Gradle 9.4.1, Spotless, Checkstyle, Error Prone, NullAway, ArchUnit, Javadoc, and the zero-GC `NativePhysicsBridge`.
