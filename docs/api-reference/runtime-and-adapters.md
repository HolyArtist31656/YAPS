# Runtime and WPILib adapters

Public simulation facade in `yaps.core.runtime`, FFM bridge in `yaps.core.nativebridge`, and WPILib 2027 adapters in `yaps.adapters.wpilib`.

## `yaps.core.runtime.YapsWorld`

**Deprecated.** It keeps working, but new code should use [`SimWorld`](sim-world.md).

`AutoCloseable` simulation runtime coupling MuJoCo 4.1.0 FFM rigid-body physics, swerve traction, back-EMF current limiting, 2-RC battery sag, 3D ballistics, and compliant arena elements.

### World factories

* **`create(RobotSimulationConfig config, Path nativeLibraryPath)`** (`YapsWorld`): Opens a live 1 kHz single-robot MuJoCo 4.1.0 world with perimeter walls.
* **`create(RobotSimulationConfig config, Path nativeLibraryPath, RobotModel robot)`** (`YapsWorld`): Opens the same world with a custom robot in place of the built-in chassis. See [Custom robots](#custom-robots).
* **`createMultiRobot(RobotSimulationConfig config, Path nativeLibraryPath, int robotCount)`** (`YapsWorld`): Opens a live multi-robot MuJoCo 4.1.0 arena (`1..6` colliding robots).
* **`createArena(RobotSimulationConfig config, Path nativeLibraryPath, int robotCount, int gamePieceCount, double gamePieceRadiusMeters, double gamePieceMassKilograms, List<ArenaObstacle> obstacles)`** (`YapsWorld`): Opens a 500 Hz multi-threaded MuJoCo arena with `robotCount` robots and a pool of `gamePieceCount` 3D spherical game pieces.
* **`createArena(RobotSimulationConfig config, Path nativeLibraryPath, int robotCount, int gamePieceCount, double gamePieceRadiusMeters, double gamePieceMassKilograms, List<ArenaObstacle> obstacles, ArenaFieldSpec fieldSpec)`** (`YapsWorld`): Opens a 500 Hz arena including compliant perimeter walls, 3D Bump ramps, hexagonal Hub funnels, and backstop nets from [`ArenaFieldSpec`](scene-and-compliant-arena.md).
* **`createHeadless(RobotSimulationConfig config)`** (`YapsWorld`): Pure-JVM fallback world for CI machines without a native library.
* **`createHeadlessMultiRobot(RobotSimulationConfig config, int robotCount)`** (`YapsWorld`): Pure-JVM multi-robot fallback world.
* **`createHeadlessArena(RobotSimulationConfig config, int robotCount, int gamePieceCount, double gamePieceRadiusMeters)`** (`YapsWorld`): Pure-JVM multi-robot + game-piece fallback arena.

### Stepping, drivetrain, and pose sync

* **`stepRobotPeriod()`** (`YapsWorldSnapshot`): Advances one 20 ms robot period (`500 Hz` in multi-ball arenas, `1000 Hz` in single-robot worlds) and returns an immutable snapshot.
* **`latestImuSample()`** (`BodyFrameImuModel.ImuSample`): Returns the IMU sample of the latest 1 kHz substep. Call it from a `HardwareSimulationAdapter` to read the IMU faster than 50 Hz.
* **`setHolonomicDriveTarget(double vxWorldMps, double vyWorldMps, double omegaRadPerSec)`** (`void`): Tracks world-frame chassis speeds. Each wheel is limited by its grip, its motor and its current limits, and pushes only while it touches the ground.
* **`setRobotHolonomicDriveTarget(int robotIndex, double vxWorldMps, double vyWorldMps, double omegaRadPerSec)`** (`void`): Commands holonomic velocity for robot `0..robotCount - 1` (NPC robots too).
* **`setDriveModuleInputs(double frontLeftVolts, double frontRightVolts, double backLeftVolts, double backRightVolts, double frontLeftSteerRad, double frontRightSteerRad, double backLeftSteerRad, double backRightSteerRad)`** (`void`): Drives the primary robot with a voltage and an angle per module. Angles are robot-relative: `0` is forward and `+pi/2` is left.
* **`setDriveModuleAngles(double frontLeftSteerRad, double frontRightSteerRad, double backLeftSteerRad, double backRightSteerRad)`** (`void`): Points the modules without changing their voltages. Call it every robot period when registered adapters supply the voltages.
* **`setDriveModuleVoltages(double frontLeftVolts, double frontRightVolts, double backLeftVolts, double backRightVolts)`** (`void`): Sets the module voltages and keeps the latest angles, which start at `0`.
* **`driveModuleRotorPositionRadians(int moduleIndex)`** / **`driveModuleRotorVelocityRadPerSec(int moduleIndex)`** / **`driveModuleStatorCurrentAmps(int moduleIndex)`** (`double`): Drive motor state of one module, before the gearbox. The index is `0` front left, `1` front right, `2` back left, `3` back right.
* **`simulationTimeSeconds()`** (`double`): Simulated time since the world was created.
* **`hardwareAdapters()`** (`List<HardwareSimulationAdapter>`): Adapters registered with [`withHardwareAdapter(...)`](config-and-verification.md#builder-methods), in order.
* **`setRobotPose(double xMeters, double yMeters, double yawRad)`** (`void`): Moves the primary robot in Blue-origin NWU coordinates and **keeps its current linear and angular velocity**. Use it to resync a moving robot with odometry.
* **`setRobotPose(double xMeters, double yMeters, double zMeters, double yawRad, boolean zeroVelocity)`** (`void`): Moves the primary robot to a 3D pose. Pass `true` to stop it, or `false` to keep its velocity.
* **`setRobotPose(int robotIndex, double xMeters, double yMeters, double zMeters, double yawRad, boolean zeroVelocity)`** (`void`): Same as above for robot `0..robotCount - 1`.
* **`isBrownedOut()`** (`boolean`): Returns `true` when battery voltage dropped to or below `brownoutVoltageVolts` on the latest step.

### Velocity mode and voltage mode

The primary robot is in one of two modes. The last call decides:

* **Velocity mode**: selected by `setHolonomicDriveTarget(...)`. YAPS steers the modules. It ignores module voltages and angles, but remembers them.
* **Voltage mode**: selected by `setDriveModuleInputs(...)` or `setDriveModuleVoltages(...)`. This drops the velocity target. A new world starts here, with `0 V` and all modules at `0 rad`.
* **No change**: `setDriveModuleAngles(...)` and registered adapters never switch the mode.

Once a registered adapter has sent a voltage other than zero, it sets the voltage of its module 1000 times per second and replaces the value from these methods.

Modules turn to their angle at once. Steered wheels resist sliding sideways, up to the grip of the tire. This starts with the first angle other than `0`. If you never steer, the robot keeps the simpler straight-ahead model, in which only rolling losses slow a sideways slide.

### Custom robots

`yaps.core.scene.RobotModel` wraps a robot's own MJCF document:

```java
RobotModel robot = RobotModel.fromMjcf(Path.of("robot.xml"), "robot"); // "robot" is the root body

try (YapsWorld world = YapsWorld.create(config, nativeLib, robot)) {
  world.setMotorCommand("elevator", 0.5);
  world.stepRobotPeriod();
  double height = world.jointPosition("j_elevator");
}
```

* **`RobotModel.fromMjcf(Path mjcfFile, String rootBodyName)`** / **`fromMjcfString(String mjcfXml, Path assetDirectory, String rootBodyName)`** (`RobotModel`): Relative mesh paths start from the file's folder or `assetDirectory`. The root body needs a `<freejoint/>`. The document's floor, lights and solver options are ignored.
* **`withOriginHeightMeters(double heightMeters)`** (`RobotModel`): Height of the root body's origin above the carpet. The default is `0.0`, which matches AdvantageScope models. The built-in chassis uses `0.15`.
* **`withComponentBodies(String... bodyNames)`** (`RobotModel`): Bodies to report as AdvantageScope components, in the order of `components` in the model's `config.json`. The default is every body below the root, in the order of the MJCF, with or without a joint.
* **`componentBodyNames()`** (`List<String>`): The bodies behind `YapsWorldSnapshot.robotComponentPoses()`, in the same order.
* **`setMotorCommand(String actuatorName, double value)`** (`void`): Sets MuJoCo `ctrl` for one actuator. It holds until changed and starts at `0`. The actuator type in the MJCF decides what the value means.
* **`jointPosition(String jointName)`** / **`jointVelocity(String jointName)`** (`double`): State of a slide joint (m, m/s) or hinge joint (rad, rad/s) after the latest step.
* **`motorNames()`** / **`jointNames()`** (`Set<String>`): Names as written in the MJCF.

The world adds four massless, frictionless wheel spheres at the corners of a `trackWidthMeters` square. Give the CAD wheels `contype="0" conaffinity="0"`, or they drag on the carpet. Mass and center of mass come from the MJCF, so `chassisMassKilograms` and `centerOfMassHeightMeters` are not used. The grip of each wheel assumes that the center of mass stays at its starting height, centered between the wheels; tipping uses the real one. Mechanism motors do not draw battery current yet. A custom robot needs a native library with MuJoCo, and works in single-robot worlds without game pieces.

### Arena game pieces and compliant field queries

* **`YapsWorld.ArenaObstacle(double minX, double minY, double maxX, double maxY, double heightMeters)`**: Axis-aligned static box obstacle in Blue-origin meters. Deprecated, use [`FieldObstacle`](sensors-and-field-spi.md). `toFieldObstacle(name)` converts one.
* **`setGamePiecePose(int index, double x, double y, double z, boolean zeroVelocity)`** (`void`): Places game piece `index` onto the field.
* **`launchGamePiece(int index, double x, double y, double z, double vx, double vy, double vz)`** (`void`): Spawns and launches game piece `index` with 3D world velocity (`m/s`) and no spin.
* **`launchGamePiece(int index, double x, double y, double z, double vx, double vy, double vz, double wx, double wy, double wz)`** (`void`): Same launch with world-frame spin (`rad/s`). Backspin on a shot toward `+X` is a negative `wy`.
* **`parkGamePiece(int index)`** (`void`): Moves a held or scored game piece to a shelf far outside the field. The ball center goes to `z = +50.05 m`, just above the `parking_floor` at `z = +49.85 m`.
* **`isGamePieceActive(int index)`** (`boolean`): Returns `true` when game piece `index` is active on the arena floor or in flight.
* **`pollFunnelCaptures(List<ArenaFieldSpec.HubFunnel> funnels, List<String> outAlliances)`** (`int`): Parks game pieces that dropped into a Hub funnel throat and pieces more than `0.25 m` outside the field. Each captured piece adds its funnel's alliance, `"BLUE"` or `"RED"`, to `outAlliances`. The return value is the number of captured pieces **plus** the number of out-of-bounds pieces, so count the new `outAlliances` entries to keep score.
* **`allRobotPosesBlueOrigin()`** / **`allRobotPosesCenterOrigin()`** (`List<TelemetryPose>`): Returns poses for all `robotCount` robots.
* **`activeGamePiecePosesBlueOrigin()`** / **`activeGamePiecePosesCenterOrigin()`** (`List<TelemetryPose>`): Returns poses for all non-parked game pieces.
* **`flexingFieldPanelPosesBlueOrigin()`** (`List<TelemetryPose>`): Returns live 6-DoF poses for flexing perimeter walls, hexagonal funnel panels, and backstop nets.
* **`maxPerimeterFlexMeters()`** (`double`): Peak outward wall deflection in meters on the current tick.
* **`maxFunnelFlexDegrees()`** (`double`): Peak angular deflection in degrees across all hexagonal funnel panels relative to rest.

## `yaps.core.runtime.YapsWorldSnapshot`

Immutable `record` returned by `YapsWorld.stepRobotPeriod()`:

* **`simulatedTimeSeconds()`** (`double`): Elapsed simulation time in seconds.
* **`batteryVoltageVolts()`** (`double`): Terminal battery voltage after 2-RC Peukert sag.
* **`totalSupplyCurrentAmps()`** (`double`): Battery current in amps. It is negative when braking returns more current than the robot uses.
* **`peakMotorWindingTempCelsius()`** (`double`): Hottest drive motor winding temperature in Celsius.
* **`imuSample()`** (`BodyFrameImuModel.ImuSample`): Body-frame specific force and angular velocity reading.
* **`robotPoseBlueOrigin()`** (`TelemetryPose`): Primary robot 3D pose in Blue-origin NWU meters.
* **`robotPoseCenterOrigin()`** (`TelemetryPose`): Primary robot 3D pose in Center-origin meters.
* **`activeProjectiles()`** (`List<ProjectileFlightState>`): Active analytical RK4 projectile states.
* **`activeContactCount()`** (`int`): Active MuJoCo contact count (`0` in headless fallback mode).
* **`mujocoNativeActive()`** (`boolean`): `true` when backed by the live MuJoCo 4.1.0 native bridge.
* **`robotOriginHeightMeters()`** (`double`): Height of the robot pose above the carpet when the wheels touch it.
* **`robotComponentPoses()`** (`List<TelemetryPose>`): Poses of a custom robot's components relative to the robot pose. Empty for the built-in chassis.

## `yaps.adapters.wpilib.YapsAdvantageScopeTelemetry`

**Deprecated.** Use [`withTelemetry(...)`](sim-world.md#telemetry-topics). The topic names are the same.

Structured WPILib `Pose3d.struct` and `Pose3d[].struct` NT4 publisher for AdvantageScope v27 (`AutoCloseable`). `publish(...)` and `publishArena(...)` lower robot poses by `robotOriginHeightMeters` (`0.150 m` for the built-in chassis), so robot CAD models sit flush on the carpet (`z = 0.0`).

* **`create(NetworkTableInstance ntInstance, String tableName)`** (`YapsAdvantageScopeTelemetry`): Creates publishers under `tableName` (typically `"YAPS"`).
* **`create(NetworkTable table)`** (`YapsAdvantageScopeTelemetry`): Creates publishers inside an existing `NetworkTable`.
* **`withBlueOriginCompact(int gamePieceStride)`** (`YapsAdvantageScopeTelemetry`): Publishes Blue-origin topics only and decimates `GamePiecesBlueOrigin` to every `gamePieceStride` ticks (`7` = `140 ms`, keeping 160-second 504-ball `.wpilog` files `< 75 MiB`).
* **`withCenterOriginCompact(int gamePieceStride)`** (`YapsAdvantageScopeTelemetry`): Publishes Center-origin topics only with game-piece striding.
* **`publish(YapsWorldSnapshot snapshot)`** (`void`): Publishes single-robot pose, `RobotComponentPoses`, projectile poses, battery voltage, current, motor temperature, and contact count.
* **`publishArena(YapsWorld world, YapsWorldSnapshot snapshot)`** (`void`): Publishes primary robot pose, `NpcRobotPoses*`, `GamePieces*`, `FlexingFieldPanelsBlueOrigin`, `MaxPerimeterFlexMm`, `MaxFunnelFlexDeg`, and electrical metrics.
* **`toBlueOriginPose3d(YapsWorldSnapshot)`** / **`toCenterOriginPose3d(YapsWorldSnapshot)`** (`Pose3d`): Static converters for the raw robot pose. On flat carpet its `z` is `robotOriginHeightMeters()`, which is `0.150 m` for the built-in chassis. They do not subtract that height. Only `publish(...)` and `publishArena(...)` do.
* **`toRobotComponentPoses3d(YapsWorldSnapshot)`** (`Pose3d[]`): Static converter for the component poses, measured from the floor under the robot like the published robot pose.
* **`toPose3d(TelemetryPose)`** / **`toPose3dArray(List<TelemetryPose>)`**: Static `TelemetryPose` to WPILib `Pose3d` converters.

## `yaps.adapters.wpilib.YapsMeasureAdapter`

**Deprecated.** [`SimWorld`](sim-world.md) uses WPILib units itself.

WPILib 2027 `Measure` wrapper around `YapsWorld` and `YapsWorldSnapshot`. It caches immutable `Measure` objects and creates a new one only when a value changes.

* **`updateFrom(YapsWorldSnapshot snapshot)`** (`void`): Updates the cached values. Each value that changed since the last call gets a new `Measure`; unchanged values keep the same object.
* **`batteryVoltage()`** (`Voltage`), **`supplyCurrent()`** (`Current`), **`peakMotorTemperature()`** (`Temperature`), **`robotX()`** / **`robotY()`** / **`robotZ()`** (`Distance`): Values from the latest `updateFrom(...)` call.
* **`setHolonomicDriveTarget(YapsWorld world, LinearVelocity vx, LinearVelocity vy, AngularVelocity omega)`** (`void`): Static unit-safe holonomic command helper.
* **`setRobotPose(YapsWorld world, Distance x, Distance y, Angle yaw)`** and **`setRobotPose(YapsWorld world, Pose3d pose, boolean zeroVelocity)`** (`void`): Static unit-safe pose sync helpers. The 2D version keeps the current velocity.
* **`setDriveModuleVoltages(YapsWorld world, Voltage fl, Voltage fr, Voltage bl, Voltage br)`** (`void`): Static unit-safe module voltage helper.

## `yaps.core.nativebridge.NativePhysicsBridge`

Most programs use [`SimWorld`](sim-world.md) instead. Two ways to read a body:

* **`readBodySnapshot(int bodyIndex)`** (`RigidBodySnapshot`): Returns pose and world-frame velocities as a new record.
* **`copyBodyState(int bodyIndex, double[] outState)`** (`void`): Writes the same `BODY_STATE_VALUES` (`13`) numbers into your array without creating objects. The order is position XYZ, quaternion WXYZ, linear velocity XYZ and angular velocity XYZ.

## `WpilibSwerveSimBridge`, `WpilibMotorControllerAdapter`, and `YapsNativeLoader`

**Deprecated.** Use [`SwerveDriveSim`](sim-world.md#swervedrivesim) and [`MotorSimAdapter`](sim-world.md#motorsimadapter). `SimWorld` finds the native library by itself.

* **`WpilibMotorControllerAdapter(String adapterName, DoubleSupplier voltageCommandSupplier, RotorStateConsumer stateConsumer)`**: Bridges vendor motor voltage commands to `(posRad, velRadPerSec, busVolts, simTimeSec)` state updates. A callback with five parameters, `(posRad, velRadPerSec, busVolts, statorAmps, simTimeSec)`, also gets the stator current.
* **`WpilibSwerveSimBridge(YapsWorld world, WpilibMotorControllerAdapter frontLeft, WpilibMotorControllerAdapter frontRight, WpilibMotorControllerAdapter backLeft, WpilibMotorControllerAdapter backRight, DoubleConsumer busVoltageConsumer, Consumer<double[]> advantageScopePoseConsumer)`**: Connects four drive motors to the primary robot.
  * **`update()`** (`YapsWorldSnapshot`): Call it every 20 ms. It reads the voltages and angles, steps the world, and sends each adapter the rotor state of its own module.
  * **`withModuleAngles(Supplier<Rotation2d> frontLeftAngle, Supplier<Rotation2d> frontRightAngle, Supplier<Rotation2d> backLeftAngle, Supplier<Rotation2d> backRightAngle)`** (`WpilibSwerveSimBridge`): Reads these module angles at every `update()`.
  * **`setModuleAngles(Rotation2d frontLeftAngle, Rotation2d frontRightAngle, Rotation2d backLeftAngle, Rotation2d backRightAngle)`** (`void`): Points the modules until the next call. Suppliers from `withModuleAngles(...)` win if you use both.
* **`YapsNativeLoader.resolveLibraryPath()`** (`Optional<Path>`): Resolves `libyaps_native.so`, `libyaps_native.dylib`, or `yaps_native.dll` from `-Dyaps.native.library`, `YAPS_NATIVE_LIBRARY`, or `java.library.path`.

The bridge updates its adapters at 50 Hz. If you also register them with [`withHardwareAdapter(...)`](config-and-verification.md#builder-methods), `YapsWorld` updates them at 250 Hz and the bridge does not repeat it. Register them in the order front left, front right, back left, back right, before any other adapter. The bridge throws an `IllegalArgumentException` if the order is different.

```java
WpilibSwerveSimBridge bridge =
    new WpilibSwerveSimBridge(world, fl, fr, bl, br, volts -> {}, pose -> {})
        .withModuleAngles(
            () -> modules[0].angle, () -> modules[1].angle,
            () -> modules[2].angle, () -> modules[3].angle);
```

Here `modules` is your `SwerveModuleVelocity[]` with the latest angle of each module.

## Maven and 4-OS `jniDependencies`

`vendordep/YAPS.json` pulls `yaps-spi`, `yaps-core`, `yaps-adapters`, and 4-OS `yaps-native` zips (bundling both `yaps_native` and MuJoCo 4.1.0 runtime libraries for `windowsx86-64`, `osxuniversal`, `linuxx86-64`, and `linuxarm64`) from `https://holyartist31656.github.io/YAPS/maven/releases`.
