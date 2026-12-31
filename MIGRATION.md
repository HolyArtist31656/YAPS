# Moving to the YAMS-style YAPS API

YAPS has a new API that works like [YAMS](https://yams.yassrobotics.com): `withX(...)` setters, `getX()` getters and WPILib units. This guide shows how to move from the classes of `v0.9.x` to the new ones.

**Nothing breaks if you do not move yet.** The old classes are deprecated, but they still work and run the same physics. No date is set for removing them. One case changes your simulation even without a code change: [your own field pack](#behavior-to-know-about).

## Why the API changed

YAPS is still before `1.0`, so this is the best time to settle its names.

- **One style for both libraries.** A team that has written a YAMS `ArmConfig` can now read a YAPS config. There is no builder and no `build()`.
- **Units in the types.** `withMass(Kilograms.of(56))` cannot be confused with pounds. The old API took plain numbers.
- **No setup code.** `SimWorld` finds the native library and publishes telemetry by itself.
- **Names that are true.** `MatchReplayVerifier` never replayed a match, and `WpilogSysIdCalibrator` never opened a `.wpilog` file.
- **No season in the core.** The 2026 field is now a field pack, like the one you would write for the next game.

## Robot config

```java
// Before
RobotSimulationConfig robot =
    RobotSimulationConfig.builder()
        .withPhoenixSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM, 56.0, 0.60)
        .withWheelRadiusMeters(SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM.radiusMeters())
        .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
        .withDriveCurrentLimits(60.0, 40.0)
        .withDeterministicSeed(2026L)
        .build();

// After
RobotSimConfig robot =
    new RobotSimConfig()
        .withMass(Kilograms.of(56.0))
        .withTrackWidth(Meters.of(0.60))
        .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE_PULL_TESTED)
        .withDriveMotor(DCMotor.getKrakenX60Foc(1))
        .withStatorCurrentLimit(Amps.of(60.0))
        .withSupplyCurrentLimit(Amps.of(40.0))
        .withCanBus(CanBusProfile.CAN_FD_SYSTEMCORE)
        .withSeed(2026L);
```

## Creating a world

```java
// Before
YapsWorld world =
    YapsNativeLoader.resolveLibraryPath()
        .map(library -> YapsWorld.create(robot, library))
        .orElseGet(() -> YapsWorld.createHeadless(robot));

world.setHolonomicDriveTarget(2.0, 0.0, 0.0);
YapsWorldSnapshot snapshot = world.stepRobotPeriod();

// After
SimWorld world = new SimWorld(new SimWorldConfig(robot));

world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-2.0, 0.0, 0.0)); // X is turned, see below
world.simIterate();
Pose2d pose = world.getSimPose();
```

## Swerve modules

```java
// Before
WpilibSwerveSimBridge bridge =
    new WpilibSwerveSimBridge(
            world, frontLeft, frontRight, backLeft, backRight, volts -> {}, pose -> {})
        .withModuleAngles(
            () -> modules[0].angle, () -> modules[1].angle,
            () -> modules[2].angle, () -> modules[3].angle);
bridge.update(); // every 20 ms

// After
SwerveDriveSim drive =
    new SwerveDriveSim(world, frontLeft, frontRight, backLeft, backRight)
        .withModuleAngles(
            () -> modules[0].angle, () -> modules[1].angle,
            () -> modules[2].angle, () -> modules[3].angle);
drive.simIterate(); // every 20 ms, instead of world.simIterate()
```

The four motors were `WpilibMotorControllerAdapter` objects. They are now [`MotorSimAdapter`](docs/api-reference/motor-sim-adapter.md) objects with the same constructor arguments.

## Game pieces and scoring

```java
// Before
ArenaFieldSpec field = ArenaFieldSpec.rebuilt2026Default(16.54, 8.07);
YapsWorld world =
    YapsWorld.createArena(robot, library, 1, 24, 0.075, 0.2155, List.of(), field);
List<String> alliances = new ArrayList<>();

world.launchGamePiece(0, 3.0, 4.0, 0.6, 7.0, 0.0, 7.0);
world.stepRobotPeriod();
world.pollFunnelCaptures(field.funnels(), alliances); // "BLUE" or "RED"

// After
SimWorld world =
    new SimWorld(
        new SimWorldConfig(robot).withSeasonField("rebuilt").withGamePieceCount(24));

// The same shot, seen from the center of the field.
world
    .getGamePieces()
    .launch(new Translation3d(5.27, 0.035, 0.6), new Translation3d(-7.0, 0.0, 7.0));
world.simIterate();
for (ScoredGamePiece piece : world.getGamePieces().pollScored()) {
  System.out.println(piece.alliance()); // AllianceColor.BLUE or AllianceColor.RED
}
world.getGamePieces().pollOutOfBounds(); // parks the pieces that left the field
```

## Field packs

`withSeasonField("rebuilt")` sets the field size, the carpet, the Towers, the ramps, the Hubs, and the size and mass of the FUEL.

```java
// Before
new SimWorldConfig(robot)
    .withField(ArenaFieldSpec.rebuilt2026Default(16.54, 8.07))
    .withObstacles(List.of(new YapsWorld.ArenaObstacle(0.90, 3.55, 1.45, 4.52, 1.98)));

// After
new SimWorldConfig(robot).withSeasonField("rebuilt");
```

For your own boxes, use `FieldObstacle`. It takes the center and half the size, not the corners:

```java
new SimWorldConfig(robot)
    .withObstacles(FieldObstacle.standingOnCarpet("cart", 8.0, 4.0, 0.3, 0.5, 1.0));
```

To write a pack for another game, see [How do I add a new season field?](docs/documentation/how-to/kickoff-field-pack.md).

## Telemetry

```java
// Before
YapsAdvantageScopeTelemetry telemetry =
    YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS")
        .withBlueOriginCompact(1);
telemetry.publishArena(world, snapshot);

// After
SimWorld world =
    new SimWorld(new SimWorldConfig(robot).withTelemetry("YAPS", TelemetryVerbosity.MID));
world.updateTelemetry(); // after simIterate()
```

The topics keep their names. The verbosity decides which of them exist, as listed under [Topics](docs/api-reference/sim-world-telemetry.md#topics).

## All renamed types and methods

Everything on the left is deprecated and still works.

### Robot and world

| Before | After |
| ------ | ----- |
| `RobotSimulationConfig`, `RobotSimulationConfig.builder()` | `RobotSimConfig`, `new RobotSimConfig()` |
| `withYassSwerve(wheel, mass, track)` | `withWheel(...)`, `withMass(...)`, `withTrackWidth(...)` |
| `withPhoenixSwerve(wheel, mass, track)` | the same, and `withCanBus(CanBusProfile.CAN_FD_SYSTEMCORE)` |
| `withRevSwerve(wheel, mass, track)` | the same as `withYassSwerve` |
| `withDriveCurrentLimits(stator, supply)` | `withStatorCurrentLimit(...)`, `withSupplyCurrentLimit(...)` |
| `withDriveGearRatio(...)` | `withGearing(...)` |
| `withHardwareAdapter(...)`, four times | `withDriveAdapters(frontLeft, frontRight, backLeft, backRight)` |
| `withDeterministicSeed(...)` | `withSeed(...)` |
| `RobotSimulationConfig.Builder.withSeasonField(...)` | `SimWorldConfig.withSeasonField(...)` |
| `DrivetrainVendorProfile` | `RobotSimConfig.withCanBus(CanBusProfile)` |
| `YapsWorld` | `SimWorld`, `SimRobot`, `SimGamePieces` |
| `YapsWorld.create(...)`, `createMultiRobot(...)`, `createArena(...)` | `new SimWorld(SimWorldConfig)` |
| `YapsWorld.createHeadless(...)` and the other headless factories | `SimWorldConfig.withHeadless(true)` |
| `stepRobotPeriod()` | `simIterate()`, then `getSnapshot()` |
| `setHolonomicDriveTarget(...)` | `setFieldRelativeChassisSpeeds(...)` |
| `setRobotPose(...)` | `setSimPose(...)` |
| `setDriveModuleInputs(...)`, `setDriveModuleAngles(...)` | `getRobot(0).setModuleInputs(...)`, `setModuleAngles(...)` |
| `launchGamePiece(...)`, `setGamePiecePose(...)`, `parkGamePiece(...)` | `getGamePieces().launch(...)`, `place(...)`, `park(...)` |
| `pollFunnelCaptures(...)` | `getGamePieces().pollScored()`, `pollOutOfBounds()` |

### Field

| Before | After |
| ------ | ----- |
| `ArenaFieldSpec` | `ArenaFieldConfig` in `yaps.core.field` |
| `ArenaFieldSpec.rebuilt2026Default(16.54, 8.07)` | `withSeasonField("rebuilt")` or `RebuiltField.createConfig()` |
| `ArenaFieldSpec.appendMjcfElements(...)` | `ArenaFieldConfig.toMjcf()` |
| `PerimeterSpec` | `ArenaFieldConfig.PerimeterConfig` |
| `BumpRamp` | `ArenaFieldConfig.FieldRamp` |
| `HubFunnel`, with `"BLUE"` or `"RED"` | `ArenaFieldConfig.ScoringFunnel`, with `AllianceColor` |
| nets that every `HubFunnel` had | `ArenaFieldConfig.BackstopNet` |
| `YapsWorld.ArenaObstacle` | `SeasonFieldManifest.FieldObstacle` |
| `SimWorldConfig.withField(ArenaFieldSpec)`, `getField()` | `withField(ArenaFieldConfig)`, `getFieldConfig()` |
| `SimWorldConfig.withObstacles(List)`, `getObstacles()` | `withObstacles(FieldObstacle...)`, `getFieldObstacles()` |

`ArenaFieldSpec.toFieldConfig(length, width)` and `ArenaObstacle.toFieldObstacle(name)` convert old objects.

### Checks, presets and kernel

| Before | After |
| ------ | ----- |
| `MatchReplayVerifier.runDeterministicMatch(config, seconds)` | `ElectricalDeterminismCheck.runDutyCycleProfile(config, duration)` |
| `ReplayVerificationResult.stateStreamDigest()` | `DutyCycleProfileResult.digest()` |
| `WpilogSysIdCalibrator` | `SysIdFeedforwardFitter` |
| `SysIdSample`, `SysIdCalibrationResult` | `Sample`, `FeedforwardFit` |
| `kVVoltsPerUnitVel()`, `kAVoltsPerUnitAccel()` | `kVVoltsPerUnitVelocity()`, `kAVoltsPerUnitAcceleration()` |
| `SimulationWorldConfig.builder()...build()` | `new PhysicsKernelConfig()` in `yaps.core.nativebridge` |
| `SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM` | `BILLET_BLUE_NITRILE_PULL_TESTED` |
| `GamePieceVariationSpec.rebuiltProductionAndAging()` | `foamBallProductionAndAging()` |

### WPILib adapters

The new classes are in the package `yaps.wpilib`. The old ones are in `yaps.adapters.wpilib`.

| Before | After |
| ------ | ----- |
| `WpilibSwerveSimBridge` | `SwerveDriveSim` |
| `WpilibMotorControllerAdapter` | `MotorSimAdapter` |
| `YapsAdvantageScopeTelemetry` | `SimWorldConfig.withTelemetry(...)` or `SimWorldTelemetry` |
| `YapsMeasureAdapter` | not needed, `SimWorld` returns WPILib units |
| `YapsNativeLoader` | not needed, `SimWorld` finds the library |

## Behavior to know about

- **`SimWorld` uses the field origin of WPILib 2027.** Poses start at the center of the field, and X points to the blue wall. `YapsWorld` and the classes in `yaps.adapters.wpilib` still use the blue corner, with X toward the red wall. For a field of length `L` and width `W`, a pose `(x, y, heading)` becomes `(L/2 - x, W/2 - y, heading + 180 deg)`. Field-relative velocities and spins change the sign of X and Y. The same formulas convert back. To keep your old numbers, call `SimWorldConfig.withFieldOrigin(FieldOrigin.BLUE)`. If you create a `SimWorldTelemetryConfig` yourself, set it there too.
- **Field descriptions stay on the blue corner.** `withObstacles(...)`, `withField(...)` and field packs do not change with the origin.
- **Your own field pack is now solid.** Obstacles and MJCF elements of a pack are loaded into MuJoCo, also with the old `RobotSimulationConfig.builder().withSeasonField(...)`. Earlier versions ignored them. Check that they do not stand where your robots start.
- **The default field stays open carpet.** `StandardArenaFieldProvider` lists two pillars in its manifest. They are the only obstacles that are not loaded, so that existing simulations keep their results.
- **`withWheel(...)` also sets the wheel radius.** The old builder kept 4 in wheels until you called `withWheelRadiusMeters(...)`. If you relied on that, call `withWheelRadius(...)` after `withWheel(...)`.
- **`setSimPose(Pose2d)` keeps the velocity**, like the 2D `setRobotPose(...)`. To stop the robot as well, use `setSimPose(Pose3d, true)`.
- **`getSimPose3d()` starts at the carpet.** A robot at rest on flat carpet has the height `0`. `YapsWorld` reports `0.15 m` for the built-in chassis.
- **`"rebuilt"` is `8.07 m` wide.** The default field is `8.21 m` wide. The out-of-bounds limits follow the selected field. `FieldOrigin.CENTER` and `CENTER_RED` poses start in the middle between the walls. With `withField(...)` and bending walls on the default field, that middle moved by `0.07 m` in Y.
- **`ElectricalDeterminismCheck` uses the current limits of your robot.** `MatchReplayVerifier` always used `80 A` and `60 A`, and it still does. The two hashes are equal only for a robot with these limits.
- **Record stored hashes again.** Both checks and the IMU noise now avoid `Math.sin`, `Math.cos` and `Math.log`, so that x86-64 and ARM64 compute the same digits. Hashes from earlier versions no longer match.
- **`withCanBus(...)` does not delay your motors.** It only sets the timing of the bus that `SimWorld.getCanBus()` returns. The old vendor profiles did not delay them either.
- **One preset has a new `name()`.** `BILLET_BLUE_NITRILE_SPECTRUM` is now the same object as `BILLET_BLUE_NITRILE_PULL_TESTED`, so `name()` returns `"billet_blue_nitrile_pull_tested"`. Its grip values did not change.
- **The version is now `0.12.0`.** Before `0.11.0`, it was always `0.1.0-SNAPSHOT`. Install the vendordep again from the same URL. The Maven group and artifact names did not change.
