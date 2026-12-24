---
description: >-
  Drive the simulated robot with the voltages of your TalonFX or SPARK motors,
  and get moving encoders back.
icon: plug
---

# How do I connect Phoenix 6 and REV motors?

Wrap the simulation object of each drive motor in a [`MotorSimAdapter`](../../api-reference/motor-sim-adapter.md), and give all four to [`SwerveDriveSim`](../../api-reference/swerve-drive-sim.md). Your swerve code does not change.

You need a project with YAPS, the library of your motor vendor, and swerve code that drives four motors.

{% stepper %}
{% step %}
### Add the simulation class

This class takes your drive motors and the latest module targets. Create it only in simulation.

{% tabs %}
{% tab title="Phoenix 6" %}
```java
package first.robot;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Pounds;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import java.util.function.Supplier;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;
import yaps.wpilib.MotorSimAdapter;
import yaps.wpilib.SwerveDriveSim;

public final class SwerveSimulation {
  private final SimWorld world;
  private final SwerveDriveSim swerveSim;

  /** All in the order front left, front right, back left, back right. */
  public SwerveSimulation(
      TalonFX frontLeft,
      TalonFX frontRight,
      TalonFX backLeft,
      TalonFX backRight,
      Supplier<SwerveModuleVelocity[]> targets) {
    RobotSimConfig robotConfig =
        new RobotSimConfig()
            .withMass(Pounds.of(125))
            .withTrackWidth(Inches.of(22.75))
            .withWheel(SwerveWheelPreset.NEOPRENE_TREAD)
            .withDriveMotor(DCMotor.getKrakenX60Foc(1))
            .withGearing(6.75)
            .withStatorCurrentLimit(Amps.of(60))
            .withSupplyCurrentLimit(Amps.of(40));
    world =
        new SimWorld(
            new SimWorldConfig(robotConfig).withTelemetry("YAPS", TelemetryVerbosity.MID));
    swerveSim =
        new SwerveDriveSim(
                world,
                adapt("front left", frontLeft),
                adapt("front right", frontRight),
                adapt("back left", backLeft),
                adapt("back right", backRight))
            .withModuleAngles(
                () -> targets.get()[0].angle,
                () -> targets.get()[1].angle,
                () -> targets.get()[2].angle,
                () -> targets.get()[3].angle);
  }

  private static MotorSimAdapter adapt(String name, TalonFX talon) {
    TalonFXSimState motor = talon.getSimState();
    return MotorSimAdapter.withUnits(
        name,
        motor::getMotorVoltageMeasure,
        (position, velocity, battery, statorCurrent, time) -> {
          motor.setSupplyVoltage(battery);
          motor.setRawRotorPosition(position);
          motor.setRotorVelocity(velocity);
        });
  }

  /** Call this every 20 ms from simulationPeriodic(). */
  public void update() {
    swerveSim.simIterate();
    world.updateTelemetry();
  }
}
```
{% endtab %}

{% tab title="REVLib" %}
{% hint style="info" %}
**REVLib `2027.0.0-beta-1` or newer:** Use [`SparkSimHooks`](../../api-reference/spark-sim-hooks.md) instead. There, this form of `iterate(...)` is deprecated and ignores the battery voltage.
{% endhint %}

```java
package first.robot;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.spark.SparkSim;
import java.util.function.Supplier;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;
import yaps.wpilib.MotorSimAdapter;
import yaps.wpilib.SwerveDriveSim;

public final class SwerveSimulation {
  private final SimWorld world;
  private final SwerveDriveSim swerveSim;

  /** All in the order front left, front right, back left, back right. */
  public SwerveSimulation(
      SparkSim frontLeft,
      SparkSim frontRight,
      SparkSim backLeft,
      SparkSim backRight,
      Supplier<SwerveModuleVelocity[]> targets) {
    RobotSimConfig robotConfig =
        new RobotSimConfig()
            .withMass(Pounds.of(125))
            .withTrackWidth(Inches.of(22.75))
            .withWheel(SwerveWheelPreset.NEOPRENE_TREAD)
            .withDriveMotor(DCMotor.getNeoVortex(1))
            .withGearing(6.75)
            .withStatorCurrentLimit(Amps.of(60))
            .withSupplyCurrentLimit(Amps.of(40));
    world =
        new SimWorld(
            new SimWorldConfig(robotConfig).withTelemetry("YAPS", TelemetryVerbosity.MID));
    swerveSim =
        new SwerveDriveSim(
                world,
                adapt("front left", frontLeft),
                adapt("front right", frontRight),
                adapt("back left", backLeft),
                adapt("back right", backRight))
            .withModuleAngles(
                () -> targets.get()[0].angle,
                () -> targets.get()[1].angle,
                () -> targets.get()[2].angle,
                () -> targets.get()[3].angle);
  }

  private static MotorSimAdapter adapt(String name, SparkSim motor) {
    return MotorSimAdapter.withUnits(
        name,
        () -> Volts.of(motor.getAppliedOutput() * motor.getBusVoltage()),
        (position, velocity, battery, statorCurrent, time) ->
            // Also updates the applied output, so call it in every loop.
            motor.iterate(velocity.in(RPM), battery.in(Volts), 0.02));
  }

  /** Call this every 20 ms from simulationPeriodic(). */
  public void update() {
    swerveSim.simIterate();
    world.updateTelemetry();
  }
}
```

Create one `SparkMaxSim` or `SparkFlexSim` per motor, for example `new SparkFlexSim(spark, DCMotor.getNeoVortex(1))`.
{% endtab %}
{% endtabs %}

**Check it:** The project builds.

**If it does not work:** Compare the numbers with your robot. [Match your real robot](../tutorials/wpilib-swerve-and-runtime.md#match-your-real-robot) says where to find them.
{% endstep %}

{% step %}
### Call it from the robot loop

Create the class in `simulationStart()` and call `update()` in `simulationPeriodic()`. Delete the vendor's own physics from your code, such as a `DCMotorSim` for the drive motors. Two simulations would fight over the same encoder.

**Check it:** Drive forward. The drive encoder position in your dashboard counts up, and `YAPS/RobotPoseCenterRed` moves.

**If it does not work:**

* **The encoder counts backward**: The motor is inverted. In Phoenix 6, set `Orientation` of the simulation state to match the inversion of the motor.
* **A SPARK reports a wrong speed**: `iterate(...)` expects the unit of your encoder. If you set a velocity conversion factor, multiply the speed by it.
{% endstep %}

{% step %}
### Choose the module angles

YAPS simulates the drive motors but not the steering motors. Pick the angles that fit your code:

* **Nothing simulates your steering motors**: Pass target angles, as above. The wheels turn to them at once.
* **You simulate the steering motors yourself**: Pass the measured angles.

**Check it:** Drive to the left. The robot moves to the left and keeps its heading.

**If it does not work:** If one wheel fights the others, you pass angles from before `optimize(...)`. Use the ones after it.
{% endstep %}
{% endstepper %}

## Update the encoders more often

By default, each encoder changes once per 20 ms loop. For control loops that run faster, pass the same four adapters to `RobotSimConfig.withDriveAdapters(...)` as well. YAPS then reads the voltages 1000 times and writes the encoders 250 times per second.

For REV motors, change the last argument of `iterate(...)` to `0.004` in that case.
