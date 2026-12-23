# SimWorld, SimRobot and telemetry

The classes that robot programs use to simulate a drivetrain, other robots and game pieces. They take and return WPILib units and geometry.

* **Robot and world**: `yaps.core.config.RobotSimConfig`, and `SimWorldConfig`, `SimWorld`, `SimRobot` and `SimGamePieces` in `yaps.core.runtime`.
* **WPILib connections**: `yaps.wpilib`, for NetworkTables, swerve drives and simulated motor controllers.

These replace the older [`YapsWorld`](runtime-and-adapters.md) and [`RobotSimulationConfig`](config-and-verification.md). The older classes are deprecated, but they still work and give the same results.

## Example

This program drives a robot across the 2026 field and shows it in AdvantageScope:

```java
package first.robot;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;

public final class DriveSimulation implements AutoCloseable {
  private final SimWorld world =
      new SimWorld(
          new SimWorldConfig(
                  new RobotSimConfig()
                      .withMass(Kilograms.of(56.0))
                      .withTrackWidth(Meters.of(0.60))
                      .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE))
              .withSeasonField("rebuilt")
              .withGamePieceCount(24)
              .withTelemetry("YAPS", TelemetryVerbosity.MID));

  /** Call this every 20 ms from simulationPeriodic(). */
  public void update(ChassisVelocities fieldRelativeSpeeds) {
    world.setFieldRelativeChassisSpeeds(fieldRelativeSpeeds);
    world.simIterate();
    world.updateTelemetry();
  }

  @Override
  public void close() {
    world.close();
  }
}
```

## RobotSimConfig

Describes your robot. Every option has a default, and there is no `build()`. A world copies the values when you create it, so later changes only affect new worlds.

* **`withMass(Mass)`**: Robot with bumpers and battery. Default `56 kg`.
* **`withTrackWidth(Distance)`**: Distance between left and right wheels. Default `0.60 m`.
* **`withWheel(SwerveWheelPreset)`**: Grip **and radius** of the wheels. Default `BILLET_BLUE_NITRILE`, a 4 in wheel.
* **`withWheelRadius(Distance)`**: Another radius, for example for worn tread. Call it after `withWheel(...)`.
* **`withCenterOfMassHeight(Distance)`**: Height above the carpet. Default `0.154 m`. See [when a robot tips](../documentation/tutorials/drivetrain-and-electrical.md#when-a-robot-tips).
* **`withDriveMotor(DCMotor)`**: Drive motor of one module. Default `DCMotor.getKrakenX60Foc(1)`.
* **`withMotorThermal(MotorThermalPreset)`**: How fast that motor heats up. By default YAPS uses the known motor with the closest stall torque.
* **`withGearing(double)`**: Motor turns per wheel turn. Default `6.75`.
* **`withStatorCurrentLimit(Current)`** / **`withSupplyCurrentLimit(Current)`**: Limits per motor. Defaults `80 A` and `60 A`.
* **`withBrownoutVoltage(Voltage)`**: Battery voltage at which the drive output reaches zero. Default `6.8 V`.
* **`withBattery(LeadAcidBatteryPreset)`**: Default `COMPETITION`.
* **`withImu(BodyFrameImuPreset)`**: Default `PIGEON_TWO`.
* **`withCanBus(CanBusProfile)`**: Timing of the bus that `SimWorld.getCanBus()` returns. It does not delay your motors or sensors. Default `CAN_CLASSIC`.
* **`withDriveAdapters(frontLeft, frontRight, backLeft, backRight)`**: Connects four [`MotorSimAdapter`](#motorsimadapter) objects to the drive motors. The world then updates their encoders 250 times per second.
* **`withRobotModel(RobotModel)`**: Replaces the box chassis with a robot from your own MJCF file. See [Custom robots](runtime-and-adapters.md#custom-robots). It needs MuJoCo and a world with one robot, no game pieces, and no bending walls, ramps or funnels. Obstacles are fine.
* **`withGamePieceVariation(GamePieceVariationSpec)`**: Gives each game piece its own mass and stiffness. Default: all the same.
* **`withSeed(long)`**: Seed for all random numbers. The same seed gives the same simulation. Default `2026`.

A value that makes no sense throws a `RobotSimConfigurationException`. Its message names the method to fix.

## SimWorldConfig

Describes everything around your robot. Create it with `new SimWorldConfig(robotConfig)`.

* **`withRobotCount(int)`**: `1` to `6` robots. Robot `0` is yours. Default `1`.
* **`withGamePieceCount(int)`**: Number of game pieces. All of them start off the field. Default `0`.
* **`withGamePieceRadius(Distance)`** / **`withGamePieceMass(Mass)`**: Default: the game piece of the season field, or else a 2026 FUEL ball.
* **`withSeasonField(String)`**: Selects an installed field pack by name. `"rebuilt"` is the 2026 field with everything on it. Default: open carpet, `16.54 m` by `8.21 m`, with four rigid walls.
* **`withSeasonField(SeasonFieldProvider)`**: Uses a [field pack](../documentation/how-to/kickoff-field-pack.md) object of your own.
* **`withField(ArenaFieldConfig)`**: [Bending walls, ramps, funnels and nets](scene-and-compliant-arena.md). They replace those of the season field.
* **`withObstacles(FieldObstacle...)`**: Extra boxes that do not move, in addition to those of the season field.
* **`withNativeRequired(boolean)`**: `true` throws an `IllegalStateException` when MuJoCo is missing. Use it in tests that rely on collisions. Default `false`.
* **`withHeadless(boolean)`**: `true` runs without MuJoCo on purpose. Default `false`.
* **`withTelemetry(String tableName, TelemetryVerbosity)`**: Publishes to NetworkTables. Default: off.
* **`withFieldOrigin(FieldOrigin)`**: Origin of the published poses, `BLUE` or `CENTER`. Default `BLUE`.
* **`withGamePiecePeriod(Time)`**: Shortest time between two updates of the game piece poses. Raise it to get smaller logs. Default `20 ms`.
* **`withTelemetrySink(SimWorldTelemetrySink)`**: Sends each update to your own code too.

### Without MuJoCo

If the native library is missing, the world logs one warning and runs headless. Then only robot `0` moves, on a flat carpet without end. Nothing collides, nothing tips, and game pieces stay where you put them.

If you see this warning in a robot project, start with **WPILib: Simulate Robot Code** or `./gradlew simulateJava`. Those unpack the library for you.

## SimWorld

* **`new SimWorld(SimWorldConfig)`**: Finds the native library and creates the world. Call `close()` when you are done.
* **`simIterate()`**: Advances the world by 20 ms. Call it once per robot period, and always from the same thread.
* **`updateTelemetry()`**: Publishes the current state. Without it nothing reaches NetworkTables.
* **`getSimPose()`** / **`getSimPose3d()`**: Pose of robot `0` from the blue origin. On flat carpet, its height is `0`.
* **`setSimPose(Pose2d)`**: Moves robot `0` and keeps its velocity.
* **`setSimPose(Pose3d, boolean resetVelocity)`**: Moves robot `0` to a height. It uses only the yaw of the rotation.
* **`setFieldRelativeChassisSpeeds(ChassisVelocities)`**: Drives robot `0`, as far as its grip and motors allow. It holds until the next drive command.
* **`stop()`**: Stops robot `0` at once. It keeps its drive command, so send zero speeds first if it should stay there.
* **`getRobot(int)`** / **`getRobotCount()`** / **`getRobotPoses(FieldOrigin)`**: All robots.
* **`getGamePieces()`**: The [game pieces](#simgamepieces).
* **`getSnapshot()`**: Battery, current, motor temperature, IMU and contacts as one [`YapsWorldSnapshot`](runtime-and-adapters.md).
* **`getBatteryVoltage()`** / **`isBrownedOut()`** / **`getSimulationTime()`** / **`isNativePhysicsActive()`**: Single values.
* **`getFieldManifest()`**: Size, carpet and obstacles of the season field.
* **`getCanBus()`**: A [CAN bus model](drivetrain-and-electrical.md) that carries only the frames you send through it.
* **`getFieldPanelPoses(FieldOrigin)`** / **`getMaxPerimeterFlex()`** / **`getMaxFunnelFlex()`**: How far the field bends.
* **`launchProjectile(...)`** / **`getProjectilePoses(FieldOrigin)`**: Balls that only fly and touch nothing. They also work headless.

## SimRobot

One robot of the world, from `world.getRobot(index)`. All robots drive with chassis speeds. Only robot `0` has motors.

* **`getSimPose()`** / **`getSimPose3d()`** / **`setFieldRelativeChassisSpeeds(ChassisVelocities)`**: As in `SimWorld`.
* **`setModuleInputs(...)`**: Four voltages and four angles, in the order front left, front right, back left, back right. An angle of zero is forward, and counter-clockwise is positive.
* **`setModuleAngles(...)`**: Only the four angles. Use it when `withDriveAdapters(...)` supplies the voltages.
* **`getDriveRotorPosition(int)`** / **`getDriveRotorVelocity(int)`** / **`getDriveStatorCurrent(int)`**: State of one drive motor, before the gearbox.
* **`setMotorCommand(String, double)`** / **`getJointPosition(String)`** / **`getJointVelocity(String)`**: Mechanisms of a [custom robot](runtime-and-adapters.md#custom-robots).
* **`getComponentBodyNames()`** (`List<String>`): Moving parts of a custom robot, in the order of `getComponentPoses()`. The default is every body below the root body, in the order of the MJCF. Choose others with `RobotModel.withComponentBodies(...)`. A body without a name gives an empty string.
* **`getComponentPoses()`** (`List<Pose3d>`): Where those parts are, relative to `getSimPose3d()`. Heights start at the floor under the robot, for any `withOriginHeightMeters(...)`. Driving does not change these poses, only the joints do.

Both lists are empty for the built-in chassis.

## SimGamePieces

The world has a fixed number of game pieces, numbered from `0`. A piece is in play, or parked far outside the field.

* **`launch(Translation3d position, Translation3d velocityMps)`** (`int`): Launches the first parked piece and returns its number. It returns `-1` if all pieces are in play.
* **`launch(int, Translation3d position, Translation3d velocityMps, Translation3d angularVelocityRadPerSec)`**: Launches one piece with spin. Backspin on a shot along `+X` is a negative Y value.
* **`place(int, Translation3d)`** / **`park(int)`** / **`isActive(int)`** / **`getCount()`**: Puts a piece on the field, takes it off, or asks about it.
* **`getPoses(FieldOrigin)`**: Poses of all pieces in play.
* **`pollScored()`** (`List<ScoredGamePiece>`): Pieces that fell into a funnel since the last call, each with its `index()` and `alliance()`. Call it every robot period.
* **`pollOutOfBounds()`** (`List<Integer>`): Parks the pieces that are more than `0.25 m` outside the field and returns their numbers.

## Telemetry topics

`withTelemetry("YAPS", ...)` creates only the topics of the level you choose. Pose topics end in `BlueOrigin`, or have no suffix with `FieldOrigin.CENTER`. `RobotComponentPoses` never has a suffix, because its poses are relative to the robot.

* **`LOW`**: `RobotPoseBlueOrigin`, `BatteryVoltageVolts`.
* **`MID`** adds `RobotPosesBlueOrigin`, `NpcRobotPosesBlueOrigin`, `RobotComponentPoses`, `GamePiecesBlueOrigin`, `ProjectilesBlueOrigin`, `SupplyCurrentAmps` and `BrownedOut`.
* **`HIGH`** adds `FlexingFieldPanelsBlueOrigin`, `MaxPerimeterFlexMm`, `MaxFunnelFlexDeg`, `ActiveContacts`, `MujocoNativeActive`, `PeakMotorTempCelsius`, three `ImuAccel...MpsSq` and three `ImuGyro...RadPerSec` topics.

`RobotComponentPoses` holds `getRobot(0).getComponentPoses()` as a `Pose3d[]`. It is empty for the built-in chassis. To animate your robot model with it, see [Moving parts of a custom robot](../documentation/tutorials/sensors-and-advantagescope.md#moving-parts-of-a-custom-robot).

To publish to another NetworkTables instance, pass `new SimWorldTelemetry(new SimWorldTelemetryConfig()...)` to `withTelemetrySink(...)`. Both classes are in `yaps.wpilib`.

## SwerveDriveSim

`yaps.wpilib.SwerveDriveSim` drives robot `0` from the voltages of your swerve code. It sends the motion of each rotor back to the simulated motor controllers.

```java
SwerveDriveSim drive =
    new SwerveDriveSim(world, frontLeft, frontRight, backLeft, backRight)
        .withModuleAngles(
            () -> modules[0].angle, () -> modules[1].angle,
            () -> modules[2].angle, () -> modules[3].angle);

drive.simIterate(); // every 20 ms, instead of world.simIterate()
world.updateTelemetry();
```

* **`withModuleAngles(...)`**: Four suppliers, read at every `simIterate()`. YAPS does not simulate steering motors, so the wheels turn to these angles at once.
* **`setModuleAngles(...)`**: The same with fixed angles. Suppliers win if you use both.
* **`withBatteryVoltageConsumer(Consumer<Voltage>)`**: Receives the battery voltage after every `simIterate()`.
* **`simIterate()`**: Reads the voltages, advances the world by 20 ms and updates the motors.

## MotorSimAdapter

`yaps.wpilib.MotorSimAdapter` connects one simulated motor controller, such as a `TalonFXSimState` or a `SparkSim`.

* **`MotorSimAdapter.withUnits(String name, Supplier<Voltage>, RotorFeedbackWithUnits)`**: The callback gets position, velocity, battery voltage, stator current and time as WPILib units.
* **`new MotorSimAdapter(String name, DoubleSupplier, RotorFeedback)`**: The same with plain numbers, in rad, rad/s, V, A and s.

Position and velocity are those of the rotor, before the gearbox.

## Moving from the older classes

The [migration guide](https://github.com/HolyArtist31656/YAPS/blob/main/MIGRATION.md) shows code before and after. In short:

* **`RobotSimulationConfig.builder()`**: `new RobotSimConfig()`. The wheel now sets its radius for you.
* **`YapsWorld.create(...)`**, **`createArena(...)`**, **`createHeadless(...)`**: `new SimWorld(...)`.
* **`stepRobotPeriod()`**: `simIterate()`, then `getSnapshot()` if you need it.
* **`setHolonomicDriveTarget(...)`**: `setFieldRelativeChassisSpeeds(...)`.
* **`pollFunnelCaptures(...)`**: `getGamePieces().pollScored()` and `pollOutOfBounds()`.
* **`componentBodyNames()`** and **`YapsWorldSnapshot.robotComponentPoses()`**: `getRobot(0).getComponentBodyNames()` and `getComponentPoses()`.
* **`YapsAdvantageScopeTelemetry`**: `withTelemetry(...)` and `updateTelemetry()`. The topic names are the same.
* **`WpilibSwerveSimBridge`** and **`WpilibMotorControllerAdapter`**: `SwerveDriveSim` and `MotorSimAdapter`.
* **`YapsMeasureAdapter`**: Not needed. `SimWorld` uses WPILib units itself.
* **`YapsNativeLoader`**: Not needed. `SimWorld` finds the library. The lookup itself moved to `yaps.core.nativebridge.NativeLibraryLoader`.

Heights differ: `YapsWorld` reports the built-in chassis `0.15 m` above the carpet, and `getSimPose3d()` reports `0`. In the same way, `robotComponentPoses()` starts at the origin of the root body, and `getComponentPoses()` starts at the floor.
