---
description: One robot of a world. Drives other robots, reads motors and moves mechanisms.
icon: car-side
---

# SimRobot

One robot of a [`SimWorld`](sim-world.md), from `world.getRobot(index)`.

**Package:** `yaps.core.runtime`

All robots can drive with chassis speeds, except one from [`TankRobotSimConfig`](tank-robot-sim-config.md). Only robot `0` has motors and mechanisms.

## All robots

* **`getIndex()`**: Number of the robot. `0` is yours.
* **`getSimPose()`** and **`getSimPose3d()`**: True pose, from the origin of [`withFieldOrigin(...)`](field-origin.md).
* **`setFieldRelativeChassisSpeeds(ChassisVelocities)`**: Asks for a speed. It holds until the next one.

## Motors of robot 0

Most programs use [`SwerveDriveSim`](swerve-drive-sim.md) instead of these methods. The order is always front left, front right, back left, back right.

* **`setModuleInputs(...)`**: Four voltages, then four module angles. Zero is forward, and counter-clockwise is positive.
* **`setModuleAngles(...)`**: Only the four angles. Use it when `RobotSimConfig.withDriveAdapters(...)` supplies the voltages.
* **`setTankVoltages(left, right)`**: The two voltages of a [`TankRobotSimConfig`](tank-robot-sim-config.md) robot, positive forward. They hold until the next call. On such a robot, motor `0` is the left side and `1` the right side.
* **`getDriveRotorPosition(int)`** (`Angle`), **`getDriveRotorVelocity(int)`** (`AngularVelocity`), **`getDriveStatorCurrent(int)`** (`Current`): State of one drive motor, before the gearbox.
* **`getDriveAdapters()`**: The adapters from `withDriveAdapters(...)`.

The last drive command wins. After `setModuleInputs(...)`, the robot runs on voltages. After `setFieldRelativeChassisSpeeds(...)`, YAPS runs the motors again.

## Mechanisms of a custom robot

These need a robot from [`RobotModel`](robot-model.md). The names are those in the MJCF file.

* **`setMotorCommand(String actuatorName, double value)`**: Sends a command to one actuator. It holds until you send another one. The actuator type decides whether it is a position, a speed or a force.
* **`getJointPosition(String)`** and **`getJointVelocity(String)`**: State of a joint, in m and m/s or in rad and rad/s.
* **`getComponentBodyNames()`** (`List<String>`): The moving parts, in the order of `getComponentPoses()`.
* **`getComponentPoses()`** (`List<Pose3d>`): Where these parts are, relative to the robot. Driving does not change them.

Both lists are empty for the built-in robot.

## Example

```java
SimRobot opponent = world.getRobot(1);
opponent.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.0, 0.0));
world.simIterate();
Pose2d opponentPose = opponent.getSimPose();
```
