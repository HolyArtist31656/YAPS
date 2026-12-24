// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.lang.invoke.MethodHandle;
import java.lang.invoke.MethodHandles;
import java.lang.invoke.MethodType;
import java.util.Objects;
import java.util.function.Supplier;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * Connects the simulated SPARKs of REVLib 2027.0.0-beta-1 or newer to YAPS.
 *
 * <pre>{@code
 * SparkSimHooks sparks = new SparkSimHooks(new SparkSimConfig());
 * MotorSimAdapter frontLeft =
 *     sparks.connect("front left", new SparkFlexSim(spark, DCMotor.getNeoVortex(1)));
 * }</pre>
 *
 * <p>YAPS then moves the motors and owns the battery, and REVLib runs the firmware of each SPARK.
 * Create this object once, only in simulation. Without it, YAPS never touches REVLib.
 *
 * <p><b>Battery.</b> REVLib stops writing the battery voltage of the robot controller, because YAPS
 * has its own battery. Write it yourself, so that robot code sees the same voltage as the SPARKs:
 *
 * <pre>{@code
 * swerveSim.withBatteryVoltageConsumer(battery -> SystemcoreSim.setVInVoltage(battery.in(Volts)));
 * }</pre>
 *
 * <p>YAPS finds REVLib by name when you create this object, so it does not depend on it.
 */
public final class SparkSimHooks {

  private static final String REV_SIM = "com.revrobotics.sim.REVSim";
  private static final String SPARK_SIM = "com.revrobotics.spark.SparkSim";

  private final Class<?> sparkSimClass;
  private final MethodHandle iterate;
  private final MethodHandle setBusVoltage;
  private final MethodHandle setTemperatureSimEnabled;
  private final MethodHandle addLoad;
  private final boolean temperatureSim;

  /**
   * Applies the settings to REVLib. They hold for all SPARKs, until {@code REVSim.reset()}.
   *
   * @param config settings
   * @throws IllegalStateException if the project has no REVLib, or one older than 2027.0.0-beta-1
   */
  public SparkSimHooks(final SparkSimConfig config) {
    this(config, SparkSimHooks.class.getClassLoader());
  }

  /** Looks for REVLib in another class loader, for tests. */
  SparkSimHooks(final SparkSimConfig config, final ClassLoader loader) {
    Objects.requireNonNull(config, "config must not be null");
    this.temperatureSim = config.isTemperatureSim();
    MethodHandle autoWrite;
    MethodHandle setFidelity;
    MethodHandle setSeed;
    try {
      MethodHandles.Lookup lookup = MethodHandles.publicLookup();
      Class<?> revSim = Class.forName(REV_SIM, true, loader);
      Class<?> battery = Class.forName(REV_SIM + "$Battery", true, loader);
      Class<?> load = Class.forName(REV_SIM + "$Load", true, loader);
      Class<?> noise = Class.forName(REV_SIM + "$Noise", true, loader);
      Class<?> fidelity = Class.forName(SPARK_SIM + "$BusFidelity", true, loader);
      this.sparkSimClass = Class.forName(SPARK_SIM, true, loader);

      autoWrite =
          lookup.findStatic(
              revSim,
              "autoWriteRobotControllerVoltage",
              MethodType.methodType(void.class, boolean.class));
      setFidelity =
          MethodHandles.insertArguments(
              lookup.findStatic(
                  sparkSimClass, "setBusFidelity", MethodType.methodType(void.class, fidelity)),
              0,
              lookup
                  .findStaticGetter(fidelity, config.getBusFidelity().revName(), fidelity)
                  .invoke());
      setSeed =
          lookup
              .findVirtual(noise, "setSeed", MethodType.methodType(void.class, long.class))
              .bindTo(lookup.findStatic(revSim, "noise", MethodType.methodType(noise)).invoke());
      this.addLoad =
          lookup
              .findVirtual(battery, "addLoad", MethodType.methodType(load, Supplier.class))
              .bindTo(lookup.findStatic(revSim, "battery", MethodType.methodType(battery)).invoke())
              .asType(MethodType.methodType(AutoCloseable.class, Supplier.class));
      this.iterate =
          lookup
              .findVirtual(
                  sparkSimClass,
                  "iterate",
                  MethodType.methodType(Voltage.class, AngularVelocity.class, Angle.class))
              .asType(
                  MethodType.methodType(
                      Voltage.class, Object.class, AngularVelocity.class, Angle.class));
      this.setBusVoltage =
          lookup
              .findVirtual(
                  sparkSimClass, "setBusVoltage", MethodType.methodType(void.class, double.class))
              .asType(MethodType.methodType(void.class, Object.class, double.class));
      this.setTemperatureSimEnabled =
          lookup
              .findVirtual(
                  sparkSimClass,
                  "setTemperatureSimEnabled",
                  MethodType.methodType(void.class, boolean.class))
              .asType(MethodType.methodType(void.class, Object.class, boolean.class));
    } catch (final ReflectiveOperationException e) {
      throw new IllegalStateException(
          "SparkSimHooks needs REVLib 2027.0.0-beta-1 or newer. Add or update its vendordep.", e);
    } catch (final Throwable t) {
      throw rethrow(t);
    }
    try {
      autoWrite.invoke(false);
      setFidelity.invoke();
      setSeed.invoke(config.getNoiseSeed());
    } catch (final Throwable t) {
      throw rethrow(t);
    }
  }

  /**
   * Connects one drive motor. Pass the result to {@link SwerveDriveSim}.
   *
   * <p>From now on, YAPS turns this motor. A model from {@code SparkSim.setPlant(...)} no longer
   * moves it. Resetting the encoder and inverting the motor work as on the robot, and need nothing
   * here.
   *
   * <p>YAPS gets the voltage that the SPARK applied at the end of the previous update, so a new
   * command reaches the wheels one robot loop later. With {@code
   * RobotSimConfig.withDriveAdapters(...)} as well, it takes about 5 ms.
   *
   * @param name name of the motor, for error messages
   * @param sparkSim REVLib's {@code SparkMaxSim}, {@code SparkFlexSim} or {@code SparkSim}
   * @return adapter for this motor
   * @throws IllegalArgumentException if {@code sparkSim} is not a {@code SparkSim} of REVLib
   */
  public MotorSimAdapter connect(final String name, final Object sparkSim) {
    if (!sparkSimClass.isInstance(Objects.requireNonNull(sparkSim, "sparkSim must not be null"))) {
      throw new IllegalArgumentException(
          "The motor '"
              + name
              + "' needs a SparkMaxSim or SparkFlexSim, but got "
              + sparkSim.getClass().getName());
    }
    Motor motor = new Motor(sparkSim);
    MotorSimAdapter adapter = new MotorSimAdapter(name, () -> motor.appliedVolts, motor);
    try {
      setTemperatureSimEnabled.invokeExact(sparkSim, temperatureSim);
    } catch (final Throwable t) {
      throw rethrow(t);
    }
    // Stops REVLib's own motor model before the first loop.
    motor.iterate(0.0, 0.0);
    return adapter;
  }

  /**
   * Adds the current of something that REVLib does not simulate, such as a compressor or lights, to
   * REVLib's {@code REVSim.battery().getTotalCurrent()}.
   *
   * <p>The SPARKs do not see a lower voltage because of it, and neither does YAPS: the battery of
   * YAPS only supplies the drive motors.
   *
   * @param current supplies the current, once per simulated millisecond
   * @return handle that removes the current again when closed
   */
  public AutoCloseable addLoad(final Supplier<Current> current) {
    Objects.requireNonNull(current, "current must not be null");
    try {
      return (AutoCloseable) addLoad.invokeExact(current);
    } catch (final Throwable t) {
      throw rethrow(t);
    }
  }

  /** REVLib's methods declare no checked exceptions, so only unchecked ones are expected. */
  private static RuntimeException rethrow(final Throwable thrown) {
    if (thrown instanceof Error error) {
      throw error;
    }
    return thrown instanceof RuntimeException exception
        ? exception
        : new IllegalStateException("Unexpected error from REVLib", thrown);
  }

  /** One SPARK and the voltage it applied last. */
  private final class Motor implements MotorSimAdapter.RotorFeedback {

    private final Object sparkSim;
    private double appliedVolts;

    private Motor(final Object sparkSim) {
      this.sparkSim = sparkSim;
    }

    @Override
    public void accept(
        final double rotorPositionRadians,
        final double rotorVelocityRadPerSec,
        final double busVoltageVolts,
        final double statorCurrentAmps,
        final double simulatedTimeSeconds) {
      try {
        setBusVoltage.invokeExact(sparkSim, busVoltageVolts);
      } catch (final Throwable t) {
        throw rethrow(t);
      }
      iterate(rotorPositionRadians, rotorVelocityRadPerSec);
    }

    private void iterate(final double positionRadians, final double velocityRadPerSec) {
      AngularVelocity velocity = RadiansPerSecond.of(velocityRadPerSec);
      Angle position = Radians.of(positionRadians);
      try {
        appliedVolts = ((Voltage) iterate.invokeExact(sparkSim, velocity, position)).in(Volts);
      } catch (final Throwable t) {
        throw rethrow(t);
      }
    }
  }
}
