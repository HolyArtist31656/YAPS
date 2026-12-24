---
description: >-
  Match the simulation to your own robot, drive it with a controller, and then
  let your own swerve code run the motors.
icon: gamepad
---

# Drive a simulated swerve robot

You enter the numbers of your own robot, drive it with a controller, and connect the motors of your swerve code.

You need the project from [Add YAPS to a robot project](getting-started.md), and a controller for the second step.

The code uses commands. In **WPILib: Manage Vendor Libraries**, install **Commands v3** or **Commands v2**, but not both. If you are new to commands, take v3.

{% stepper %}
{% step %}
### Match your real robot

Collect these numbers. They matter most for how the robot accelerates:

* **Mass**: Weigh the robot with bumpers and battery.
* **Track width**: Measure between the centers of the left and right wheels.
* **Wheel tread**: Pick the closest [`SwerveWheelPreset`](../../api-reference/wheel-and-battery-presets.md). `NEOPRENE_TREAD` is the black tread of an SDS module.
* **Gearing**: How often the motor turns for one turn of the wheel. It is in the manual of your module.
* **Current limits**: Copy them from your motor configuration.

**Check it:** Read one number back. For a `125 lb` robot, `robotConfig.getMass().in(Pounds)` returns `125`.

**If it does not work:** If the wheels are not 4 in, a wheel preset may have the wrong radius. Add `withWheelRadius(...)` after `withWheel(...)`.
{% endstep %}

{% step %}
### Drive it with a controller

Put the simulation into the class that owns your drivetrain. Commands ask for speeds, and the simulation turns them into motion.

{% tabs %}
{% tab title="Commands v3" %}
```java
package first.robot;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Pounds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;

public class Drive implements Mechanism {
  private ChassisVelocities target = new ChassisVelocities();
  private SimWorld world;

  /** Drives until another command needs the drivetrain. */
  public Command driveWith(CommandGamepad controller) {
    return run(coroutine -> {
          while (true) {
            target =
                new ChassisVelocities(
                    // For a driver at the blue wall, which is toward +X.
                    // On the red alliance, put a minus in front of both.
                    4.0 * controller.getLeftY(),
                    4.0 * controller.getLeftX(),
                    -6.0 * controller.getRightX());
            coroutine.yield();
          }
        })
        .named("Drive with controller");
  }

  public void simulationStart() {
    RobotSimConfig robotConfig =
        new RobotSimConfig()
            .withMass(Pounds.of(125))
            .withTrackWidth(Inches.of(22.75))
            .withWheel(SwerveWheelPreset.NEOPRENE_TREAD)
            .withGearing(6.75);
    world =
        new SimWorld(
            new SimWorldConfig(robotConfig)
                .withSeasonField("rebuilt")
                .withTelemetry("YAPS", TelemetryVerbosity.MID));
  }

  public void simulationPeriodic() {
    world.setFieldRelativeChassisSpeeds(target);
    world.simIterate();
    world.updateTelemetry();
  }
}
```
{% endtab %}

{% tab title="Commands v2" %}
```java
package first.robot;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Pounds;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;

public class Drive extends SubsystemBase {
  private ChassisVelocities target = new ChassisVelocities();
  private SimWorld world;

  /** Drives until another command needs the drivetrain. */
  public Command driveWith(CommandGamepad controller) {
    return run(
        () ->
            target =
                new ChassisVelocities(
                    // For a driver at the blue wall, which is toward +X.
                    // On the red alliance, put a minus in front of both.
                    4.0 * controller.getLeftY(),
                    4.0 * controller.getLeftX(),
                    -6.0 * controller.getRightX()));
  }

  public void simulationStart() {
    RobotSimConfig robotConfig =
        new RobotSimConfig()
            .withMass(Pounds.of(125))
            .withTrackWidth(Inches.of(22.75))
            .withWheel(SwerveWheelPreset.NEOPRENE_TREAD)
            .withGearing(6.75);
    world =
        new SimWorld(
            new SimWorldConfig(robotConfig)
                .withSeasonField("rebuilt")
                .withTelemetry("YAPS", TelemetryVerbosity.MID));
  }

  @Override
  public void simulationPeriodic() {
    world.setFieldRelativeChassisSpeeds(target);
    world.simIterate();
    world.updateTelemetry();
  }
}
```
{% endtab %}
{% endtabs %}

`Robot` creates the drivetrain and passes on the calls from WPILib. In Commands v2, the scheduler calls `simulationPeriodic()` of every subsystem itself.

{% tabs %}
{% tab title="Commands v3" %}
```java
package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.TimedRobot;

public class Robot extends TimedRobot {
  private final Drive drive = new Drive();

  public Robot() {
    drive.setDefaultCommand(drive.driveWith(new CommandGamepad(0)));
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }

  @Override
  public void simulationStart() {
    drive.simulationStart();
  }

  @Override
  public void simulationPeriodic() {
    drive.simulationPeriodic();
  }
}
```
{% endtab %}

{% tab title="Commands v2" %}
```java
package first.robot;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.framework.TimedRobot;

public class Robot extends TimedRobot {
  private final Drive drive = new Drive();

  public Robot() {
    drive.setDefaultCommand(drive.driveWith(new CommandGamepad(0)));
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void simulationStart() {
    drive.simulationStart();
  }
}
```
{% endtab %}
{% endtabs %}

**Check it:** Start the simulation, drag your controller to `Joystick[0]` in the simulation window, and select **Teleoperated**. Push the left stick forward. The robot drives away from the blue wall.

**If it does not work:**

* **`package org.wpilib.command3 does not exist`**: The command framework is not installed.
* **It does not move**: Plug the controller in before you start the simulation. Check that the bars of `Joystick[0]` move.
* **It crawls when you let go**: The stick does not rest at zero. Add WPILib's `MathUtil.applyDeadband(...)`.
{% endstep %}

{% step %}
### Let your own code run the motors

So far, YAPS drove the motors. Now your swerve code sends a voltage to each drive motor and reads its encoder. [`MotorSimAdapter`](../../api-reference/motor-sim-adapter.md) connects one motor:

{% tabs %}
{% tab title="Phoenix 6" %}
```java
static MotorSimAdapter adapt(String name, TalonFXSimState motor) {
  return MotorSimAdapter.withUnits(
      name,
      motor::getMotorVoltageMeasure,
      (position, velocity, battery, statorCurrent, time) -> {
        motor.setSupplyVoltage(battery);
        motor.setRawRotorPosition(position);
        motor.setRotorVelocity(velocity);
      });
}
```
{% endtab %}

{% tab title="REVLib" %}
```java
static MotorSimAdapter adapt(String name, SparkSim motor) {
  return MotorSimAdapter.withUnits(
      name,
      () -> Volts.of(motor.getAppliedOutput() * motor.getBusVoltage()),
      (position, velocity, battery, statorCurrent, time) ->
          motor.iterate(velocity.in(RPM), battery.in(Volts), 0.02));
}
```
{% endtab %}
{% endtabs %}

[`SwerveDriveSim`](../../api-reference/swerve-drive-sim.md) takes four of them, always front left, front right, back left, back right:

```java
SwerveDriveSim swerveSim =
    new SwerveDriveSim(world, frontLeft, frontRight, backLeft, backRight)
        .withModuleAngles(
            () -> targets[0].angle, () -> targets[1].angle,
            () -> targets[2].angle, () -> targets[3].angle);
```

`targets` is your array of `SwerveModuleVelocity`, after `optimize(...)`. YAPS does not simulate steering motors, so the wheels turn to these angles at once.

In `simulationPeriodic()`, replace the first two lines. `swerveSim.simIterate()` also steps the world:

```java
swerveSim.simIterate();
world.updateTelemetry();
```

**Check it:** Your simulated drive encoders count up when the robot drives forward.

**If it does not work:**

* **It drives forward but never sideways**: The angles stay at zero. Pass target angles, not measured ones.
* **It moves at double speed**: `world.simIterate()` still runs as well. Remove it.
{% endstep %}
{% endstepper %}

The complete files for both vendors are in [How do I connect Phoenix 6 and REV motors?](../how-to/connect-phoenix-6-and-rev-motors.md)
