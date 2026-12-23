// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.jspecify.annotations.Nullable;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Voltage;
import yaps.core.runtime.SimRobot;
import yaps.core.runtime.SimWorld;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Drives robot 0 of a {@link SimWorld} from the four drive motors of your swerve code.
 *
 * <pre>{@code
 * SwerveDriveSim drive =
 *     new SwerveDriveSim(world, frontLeft, frontRight, backLeft, backRight)
 *         .withModuleAngles(
 *             () -> modules[0].angle, () -> modules[1].angle,
 *             () -> modules[2].angle, () -> modules[3].angle);
 *
 * // Every 20 ms, in simulation only:
 * drive.simIterate(); // instead of world.simIterate()
 * world.updateTelemetry();
 * }</pre>
 *
 * <p>Your simulated encoders update once per {@link #simIterate()}. Pass the same motors to {@code
 * RobotSimConfig.withDriveAdapters(...)} as well to update them 250 times per second.
 */
public final class SwerveDriveSim {

  private static final String[] MODULE_NAMES = {
    "front left", "front right", "back left", "back right"
  };

  private final SimWorld world;
  private final SimRobot robot;

  /** Front left, front right, back left, back right. */
  private final List<HardwareSimulationAdapter> motors;

  /** Whether the world itself already sends the rotor state to this module's motor. */
  private final boolean[] updatedByWorld;

  private final Rotation2d[] angles = {
    Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO
  };
  private @Nullable List<Supplier<Rotation2d>> angleSuppliers;
  private Consumer<Voltage> batteryVoltageConsumer = voltage -> {};

  /**
   * Connects four drive motors to robot 0.
   *
   * @param world world to drive in
   * @param frontLeft front-left drive motor
   * @param frontRight front-right drive motor
   * @param backLeft back-left drive motor
   * @param backRight back-right drive motor
   * @throws IllegalArgumentException if {@code RobotSimConfig.withDriveAdapters(...)} has one of
   *     the motors in another module
   */
  public SwerveDriveSim(
      final SimWorld world,
      final HardwareSimulationAdapter frontLeft,
      final HardwareSimulationAdapter frontRight,
      final HardwareSimulationAdapter backLeft,
      final HardwareSimulationAdapter backRight) {
    this.world = Objects.requireNonNull(world, "world must not be null");
    this.robot = world.getRobot(0);
    this.motors =
        List.of(
            Objects.requireNonNull(frontLeft, "frontLeft must not be null"),
            Objects.requireNonNull(frontRight, "frontRight must not be null"),
            Objects.requireNonNull(backLeft, "backLeft must not be null"),
            Objects.requireNonNull(backRight, "backRight must not be null"));
    this.updatedByWorld = new boolean[motors.size()];
    for (int i = 0; i < updatedByWorld.length; i++) {
      updatedByWorld[i] = isRegisteredForModule(robot.getDriveAdapters(), i);
    }
  }

  private boolean isRegisteredForModule(
      final List<HardwareSimulationAdapter> registered, final int module) {
    HardwareSimulationAdapter motor = motors.get(module);
    if (module < registered.size() && registered.get(module).equals(motor)) {
      return true;
    }
    int other = registered.indexOf(motor);
    if (other >= 0) {
      throw new IllegalArgumentException(
          "The "
              + MODULE_NAMES[module]
              + " motor '"
              + motor.adapterName()
              + "' is the "
              + MODULE_NAMES[other]
              + " motor in RobotSimConfig.withDriveAdapters(...). Use the same order in both:"
              + " front left, front right, back left, back right.");
    }
    return false;
  }

  /**
   * Reads the four module angles from these suppliers at the start of every {@link #simIterate()}.
   *
   * <p>Pass measured angles if you simulate the steering motors yourself, and target angles if you
   * do not. YAPS does not simulate steering motors.
   *
   * @param frontLeftAngle front-left module angle, zero forward and counter-clockwise positive
   * @param frontRightAngle front-right module angle
   * @param backLeftAngle back-left module angle
   * @param backRightAngle back-right module angle
   * @return this drive
   */
  public SwerveDriveSim withModuleAngles(
      final Supplier<Rotation2d> frontLeftAngle,
      final Supplier<Rotation2d> frontRightAngle,
      final Supplier<Rotation2d> backLeftAngle,
      final Supplier<Rotation2d> backRightAngle) {
    this.angleSuppliers =
        List.of(
            Objects.requireNonNull(frontLeftAngle, "frontLeftAngle must not be null"),
            Objects.requireNonNull(frontRightAngle, "frontRightAngle must not be null"),
            Objects.requireNonNull(backLeftAngle, "backLeftAngle must not be null"),
            Objects.requireNonNull(backRightAngle, "backRightAngle must not be null"));
    return this;
  }

  /**
   * Sends the battery voltage to your code after every {@link #simIterate()}.
   *
   * @param consumer receives the battery voltage
   * @return this drive
   */
  public SwerveDriveSim withBatteryVoltageConsumer(final Consumer<Voltage> consumer) {
    this.batteryVoltageConsumer = Objects.requireNonNull(consumer, "consumer must not be null");
    return this;
  }

  /**
   * Points the four modules until the next call. Suppliers from {@link #withModuleAngles} win over
   * these angles.
   *
   * @param frontLeftAngle front-left module angle, zero forward and counter-clockwise positive
   * @param frontRightAngle front-right module angle
   * @param backLeftAngle back-left module angle
   * @param backRightAngle back-right module angle
   */
  public void setModuleAngles(
      final Rotation2d frontLeftAngle,
      final Rotation2d frontRightAngle,
      final Rotation2d backLeftAngle,
      final Rotation2d backRightAngle) {
    angles[0] = Objects.requireNonNull(frontLeftAngle, "frontLeftAngle must not be null");
    angles[1] = Objects.requireNonNull(frontRightAngle, "frontRightAngle must not be null");
    angles[2] = Objects.requireNonNull(backLeftAngle, "backLeftAngle must not be null");
    angles[3] = Objects.requireNonNull(backRightAngle, "backRightAngle must not be null");
  }

  /**
   * Reads the motor voltages and module angles, advances the world by 20 ms, and sends the rotor
   * state back to the motors.
   *
   * <p>This calls {@link SimWorld#simIterate()}, so do not call that one as well. It also replaces
   * an earlier {@code setFieldRelativeChassisSpeeds(...)} of this robot.
   */
  public void simIterate() {
    List<Supplier<Rotation2d>> suppliers = angleSuppliers;
    if (suppliers != null) {
      setModuleAngles(
          suppliers.get(0).get(),
          suppliers.get(1).get(),
          suppliers.get(2).get(),
          suppliers.get(3).get());
    }
    robot.setModuleInputs(
        readVoltage(0),
        readVoltage(1),
        readVoltage(2),
        readVoltage(3),
        angles[0],
        angles[1],
        angles[2],
        angles[3]);
    world.simIterate();

    Voltage batteryVoltage = world.getBatteryVoltage();
    double time = world.getSimulationTime().in(Seconds);
    for (int i = 0; i < updatedByWorld.length; i++) {
      if (!updatedByWorld[i]) {
        motors
            .get(i)
            .publishPhysicsState(
                robot.getDriveRotorPosition(i).in(Radians),
                robot.getDriveRotorVelocity(i).in(RadiansPerSecond),
                batteryVoltage.in(Volts),
                robot.getDriveStatorCurrent(i).in(Amps),
                time);
      }
    }
    batteryVoltageConsumer.accept(batteryVoltage);
  }

  private Voltage readVoltage(final int module) {
    double volts = motors.get(module).readCommandedOutput(world.getSimulationTime().in(Seconds));
    return Volts.of(Double.isFinite(volts) ? volts : 0.0);
  }
}
