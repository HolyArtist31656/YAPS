---
description: The simulated field. Step it every 20 ms, drive your robot and read the results.
icon: globe
---

# SimWorld

A running simulation with a field, robots and game pieces.

**Package:** `yaps.core.runtime`

**Implements:** `AutoCloseable`

## Constructor

* **`new SimWorld(SimWorldConfig)`**: Finds MuJoCo and creates the world. If the library is missing, it logs `YAPS runs WITHOUT MuJoCo` and runs headless.

Use a world from one thread only. In a robot project, that is `simulationStart()` and `simulationPeriodic()`.

## Step it

* **`simIterate()`**: Advances the world by 20 ms. Call it once per robot loop.
* **`updateTelemetry()`**: Publishes the current state. Without it, nothing reaches NetworkTables.
* **`close()`**: Frees the memory of MuJoCo. Call it at the end of a test.

Poses and velocities use the origin of WPILib 2027: the center of the field, with X toward the blue wall. [`withFieldOrigin(...)`](field-origin.md) changes it.

## Drive your robot

These methods act on robot `0`.

* **`setFieldRelativeChassisSpeeds(ChassisVelocities)`**: Asks for a speed, in m/s and rad/s. The robot follows as far as its grip and motors allow. It holds until the next drive command.
* **`setSimPose(Pose2d)`**: Moves the simulated robot itself and keeps its velocity. Use it to choose where the robot starts, in autonomous or in a test. Do not call it when your code resets its odometry or corrects its pose with vision. Those change only where your code thinks the robot is.
* **`setSimPose(Pose3d, boolean resetVelocity)`**: Moves the robot to a height, and stops it if you pass `true`. Only the yaw of the rotation counts.

A [custom robot](robot-model.md) cannot be moved into a part of the field. If it would be more than 2 cm inside a wall, an obstacle or a ramp, both methods throw a `RobotSimConfigurationException` that names the part, and the robot stays where it is. This also happens if you call them while the robot climbs a Bump, because `setSimPose(...)` sets it level.

With `FieldOrigin.BLUE`, the pose `(0, 0)` is the corner of the field, so a custom robot cannot be there. With the default origin, it is the middle of the field.

* **`stop()`**: Stops the robot at once. It keeps its drive command, so send zero speeds first if it should stay there.

To drive with motor voltages, use [`SwerveDriveSim`](swerve-drive-sim.md).

## Read your robot

* **`getSimPose()`** and **`getSimPose3d()`**: True pose on the field. On flat carpet, the height is `0`.
* **`getBatteryVoltage()`** (`Voltage`) and **`isBrownedOut()`**: State of the battery.
* **`getSnapshot()`** (`YapsWorldSnapshot`): Many values at once. See [below](#yapsworldsnapshot).
* **`getSimulationTime()`** (`Time`): Simulated time since the start.
* **`isNativePhysicsActive()`**: `true` when MuJoCo runs.

## Change the physics while it runs

* **`setBrownoutVoltage(Voltage)`** and **`getBrownoutVoltage()`**: Battery voltage at which the drive motors are cut off.
* **`setCarpetFrictionScale(double)`** and **`getCarpetFrictionScale()`**: Grip of the wheels of all robots, from `0` to `2`. `1` is the normal carpet.
* **`isTunedRun()`**: `true` once one of them differed from the config.

A dashboard can do the same with [live tuning](sim-world-telemetry.md#live-tuning). [`withDeterminismLock(true)`](sim-world-config.md#repeatable-runs) refuses both.

## Other robots and game pieces

* **`getRobot(int)`** ([`SimRobot`](sim-robot.md)) and **`getRobotCount()`**: One robot, and how many there are.
* **`getRobotPoses(FieldOrigin)`** (`List<Pose3d>`): Poses of all robots.
* **`getGamePieces()`** ([`SimGamePieces`](sim-game-pieces.md)): Launches, places and scores game pieces.
* **`launchProjectile(ProjectileFlightState)`** and **`getProjectilePoses(FieldOrigin)`**: Balls that only fly and touch nothing. They also work headless.

## Field

* **`getFieldParts()`** (`SimFieldParts`): Moving parts of the field pack. `getNames()` lists them, `getPose(name, origin)` returns where one is, and `place(...)` and `launch(...)` move a loose one.
* **`getFieldManifest()`** (`SeasonFieldManifest`): Size, carpet and obstacles of the season field.
* **`getFieldPanelPoses(FieldOrigin)`**, **`getMaxPerimeterFlex()`** and **`getMaxFunnelFlex()`**: How far walls and funnels bend.
* **`getCanBus()`** (`DeterministicCanBus`): A model of a CAN bus that carries only the frames you send through it.

## YapsWorldSnapshot

A record with the state after the latest step, in plain numbers. Its poses do not follow `withFieldOrigin(...)`: `robotPoseBlueOrigin()` and `activeProjectiles()` are always from the blue corner.

* **`simulatedTimeSeconds()`**, **`batteryVoltageVolts()`**: As above.
* **`totalSupplyCurrentAmps()`**: Current from the battery. It is negative when braking returns more than the robot uses.
* **`peakMotorWindingTempCelsius()`**: Hottest drive motor.
* **`imuSample()`**: Acceleration and rotation that the IMU measures, with noise.
* **`activeContactCount()`**: Number of contacts in MuJoCo.
* **`mujocoNativeActive()`**: `true` when MuJoCo runs.

## Example

```java
try (SimWorld world = new SimWorld(new SimWorldConfig(new RobotSimConfig()))) {
  world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-2.0, 0.0, 0.0)); // To the red wall.
  for (int loop = 0; loop < 50; loop++) {
    world.simIterate();
  }
  Pose2d poseAfterOneSecond = world.getSimPose();
}
```
