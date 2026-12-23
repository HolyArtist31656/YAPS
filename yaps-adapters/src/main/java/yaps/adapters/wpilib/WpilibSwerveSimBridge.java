// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.Supplier;
import org.jspecify.annotations.Nullable;
import org.wpilib.math.geometry.Rotation2d;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Single-call {@code simulationPeriodic()} bridge connecting four WPILib/vendor swerve drive
 * adapters, battery voltage simulation, and AdvantageScope pose telemetry to {@link YapsWorld}.
 *
 * <p>Each {@link #update()} reads the four drive voltages, steps the world by 20 ms, and sends
 * every adapter the rotor position, rotor velocity, bus voltage and stator current of its own
 * module.
 *
 * <p>The adapters do not have to be registered with {@code
 * RobotSimulationConfig.Builder.withHardwareAdapter(...)}. Registered adapters are read at 1 kHz
 * and updated at 250 Hz by {@link YapsWorld} itself, so the bridge does not update them a second
 * time.
 *
 * <p>To steer, pass live module angles with {@link #withModuleAngles} or {@link #setModuleAngles}.
 * Without them all wheels point straight ahead.
 *
 * @deprecated Use {@link yaps.wpilib.SwerveDriveSim}, which works on a {@link
 *     yaps.core.runtime.SimWorld}. That world publishes its own telemetry.
 */
@Deprecated
public final class WpilibSwerveSimBridge implements AutoCloseable {

  private static final String[] MODULE_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};

  private final YapsWorld world;

  /** Front left, front right, back left, back right. */
  private final WpilibMotorControllerAdapter[] modules;

  /** Whether {@link YapsWorld} already sends the rotor state to this module's adapter. */
  private final boolean[] updatedByWorld;

  private final DoubleConsumer busVoltageConsumer;
  private final Consumer<double[]> advantageScopePoseConsumer;
  private @Nullable List<Supplier<Rotation2d>> moduleAngles;

  /**
   * Creates a WPILib swerve simulation bridge around an initialized {@link YapsWorld}.
   *
   * @param world initialized YAPS simulation world
   * @param frontLeft front-left swerve drive adapter
   * @param frontRight front-right swerve drive adapter
   * @param backLeft back-left swerve drive adapter
   * @param backRight back-right swerve drive adapter
   * @param busVoltageConsumer callback updating simulated SystemCore bus voltage
   * @param advantageScopePoseConsumer callback publishing 7-element AdvantageScope pose arrays
   * @throws IllegalArgumentException if an adapter is registered on the world for another module
   */
  public WpilibSwerveSimBridge(
      final YapsWorld world,
      final WpilibMotorControllerAdapter frontLeft,
      final WpilibMotorControllerAdapter frontRight,
      final WpilibMotorControllerAdapter backLeft,
      final WpilibMotorControllerAdapter backRight,
      final DoubleConsumer busVoltageConsumer,
      final Consumer<double[]> advantageScopePoseConsumer) {
    this.world = Objects.requireNonNull(world, "world must not be null");
    this.modules =
        new WpilibMotorControllerAdapter[] {
          Objects.requireNonNull(frontLeft, "frontLeft must not be null"),
          Objects.requireNonNull(frontRight, "frontRight must not be null"),
          Objects.requireNonNull(backLeft, "backLeft must not be null"),
          Objects.requireNonNull(backRight, "backRight must not be null")
        };
    this.busVoltageConsumer =
        Objects.requireNonNull(busVoltageConsumer, "busVoltageConsumer must not be null");
    this.advantageScopePoseConsumer =
        Objects.requireNonNull(
            advantageScopePoseConsumer, "advantageScopePoseConsumer must not be null");
    this.updatedByWorld = new boolean[modules.length];
    for (int i = 0; i < modules.length; i++) {
      updatedByWorld[i] = isRegisteredForModule(world.hardwareAdapters(), i);
    }
  }

  private boolean isRegisteredForModule(
      final List<HardwareSimulationAdapter> registered, final int module) {
    // WpilibMotorControllerAdapter has identity equality, so indexOf finds this very instance.
    if (module < registered.size() && registered.get(module).equals(modules[module])) {
      return true;
    }
    int index = registered.indexOf(modules[module]);
    if (index >= 0) {
      throw new IllegalArgumentException(
          MODULE_NAMES[module]
              + " is registered as hardware adapter "
              + index
              + " but must be number "
              + module
              + ". Register the modules first, in the order front left, front right, back left,"
              + " back right.");
    }
    return false;
  }

  /**
   * Reads the four module angles from these suppliers at the start of every {@link #update()}.
   *
   * <p>Angles are robot-relative and counter-clockwise positive, as in WPILib swerve kinematics.
   * Pass measured angles if your program simulates the steering motors, and target angles if it
   * does not. YAPS does not simulate steering motors.
   *
   * @param frontLeftAngle supplier of the front-left module angle
   * @param frontRightAngle supplier of the front-right module angle
   * @param backLeftAngle supplier of the back-left module angle
   * @param backRightAngle supplier of the back-right module angle
   * @return this bridge
   */
  public WpilibSwerveSimBridge withModuleAngles(
      final Supplier<Rotation2d> frontLeftAngle,
      final Supplier<Rotation2d> frontRightAngle,
      final Supplier<Rotation2d> backLeftAngle,
      final Supplier<Rotation2d> backRightAngle) {
    this.moduleAngles =
        List.of(
            Objects.requireNonNull(frontLeftAngle, "frontLeftAngle must not be null"),
            Objects.requireNonNull(frontRightAngle, "frontRightAngle must not be null"),
            Objects.requireNonNull(backLeftAngle, "backLeftAngle must not be null"),
            Objects.requireNonNull(backRightAngle, "backRightAngle must not be null"));
    return this;
  }

  /**
   * Points the four modules. The angles hold until the next call. Suppliers given to {@link
   * #withModuleAngles} replace them at the next {@link #update()}.
   *
   * @param frontLeftAngle front-left module angle, robot-relative and counter-clockwise positive
   * @param frontRightAngle front-right module angle
   * @param backLeftAngle back-left module angle
   * @param backRightAngle back-right module angle
   */
  public void setModuleAngles(
      final Rotation2d frontLeftAngle,
      final Rotation2d frontRightAngle,
      final Rotation2d backLeftAngle,
      final Rotation2d backRightAngle) {
    world.setDriveModuleAngles(
        Objects.requireNonNull(frontLeftAngle, "frontLeftAngle must not be null").getRadians(),
        Objects.requireNonNull(frontRightAngle, "frontRightAngle must not be null").getRadians(),
        Objects.requireNonNull(backLeftAngle, "backLeftAngle must not be null").getRadians(),
        Objects.requireNonNull(backRightAngle, "backRightAngle must not be null").getRadians());
  }

  /**
   * Reads all four swerve drive commands and module angles, steps {@link YapsWorld} by one 20 ms
   * WPILib robot period, sends the rotor state back to the adapters, updates bus voltage, and
   * publishes the AdvantageScope Center-origin pose array.
   *
   * <p>This selects voltage mode, so it overrides an earlier {@link
   * YapsWorld#setHolonomicDriveTarget}.
   *
   * @return resulting immutable world snapshot
   */
  public YapsWorldSnapshot update() {
    List<Supplier<Rotation2d>> angles = moduleAngles;
    if (angles != null) {
      setModuleAngles(
          angles.get(0).get(), angles.get(1).get(), angles.get(2).get(), angles.get(3).get());
    }
    double commandTime = world.simulationTimeSeconds();
    world.setDriveModuleVoltages(
        modules[0].readCommandedOutput(commandTime),
        modules[1].readCommandedOutput(commandTime),
        modules[2].readCommandedOutput(commandTime),
        modules[3].readCommandedOutput(commandTime));
    YapsWorldSnapshot snapshot = world.stepRobotPeriod();
    for (int i = 0; i < modules.length; i++) {
      if (!updatedByWorld[i]) {
        modules[i].publishPhysicsState(
            world.driveModuleRotorPositionRadians(i),
            world.driveModuleRotorVelocityRadPerSec(i),
            snapshot.batteryVoltageVolts(),
            world.driveModuleStatorCurrentAmps(i),
            world.simulationTimeSeconds());
      }
    }
    busVoltageConsumer.accept(snapshot.batteryVoltageVolts());
    advantageScopePoseConsumer.accept(snapshot.advantageScopeCenterPoseArray());
    return snapshot;
  }

  @Override
  public void close() {
    world.close();
  }
}
