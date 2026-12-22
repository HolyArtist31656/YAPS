# WPILib swerve and YapsWorld runtime

Wire your WPILib 2027 robot project to [`YapsWorld`](../../api-reference/runtime-and-adapters.md) using `yaps-adapters` and `vendordep/YAPS.json`.

Every example below targets SystemCore, Java 25, and the `first.robot` package layout.

## Before you start

* You need a WPILib 2027 Java 25 robot project.
* You should know which motor vendor controls your four swerve drive wheels (YASS/YAMS, CTRE Phoenix 6, or REVLib).

{% stepper %}
{% step %}
### Add the YAPS vendordep

Copy `vendordep/YAPS.json` into your project's `vendordeps/` folder (or install from `https://holyartist31656.github.io/YAPS/vendordeps/YAPS.json`). It pulls `yaps-spi`, `yaps-core`, `yaps-adapters`, and the 4-OS `yaps-native` + MuJoCo 4.1.0 shared libraries (`windowsx86-64`, `osxuniversal`, `linuxx86-64`, `linuxarm64`).

Add `--enable-native-access=ALL-UNNAMED` to your simulation JVM arguments in `build.gradle`:

```groovy
tasks.withType(JavaExec).configureEach {
  jvmArgs '--enable-native-access=ALL-UNNAMED'
}
```

**Check it:** Running `./gradlew compileJava` downloads the `yaps` artifacts without errors.
{% endstep %}

{% step %}
### Wire YapsWorld and AdvantageScope telemetry

Create [`RobotSimulationConfig`](../../api-reference/config-and-verification.md), resolve the native bridge with [`YapsNativeLoader`](../../api-reference/runtime-and-adapters.md) (falling back to `createHeadless` in pure-JVM CI), and publish structured AdvantageScope v27 `Pose3d.struct` topics with [`YapsAdvantageScopeTelemetry`](../../api-reference/runtime-and-adapters.md).

{% tabs %}
{% tab title="YASS / Holonomic" %}
```java
package first.robot.sim;

import org.wpilib.networktables.NetworkTableInstance;
import yaps.adapters.wpilib.YapsAdvantageScopeTelemetry;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

public final class YassSwerveSimRunner implements AutoCloseable {
  private final YapsWorld world;
  private final YapsAdvantageScopeTelemetry telemetry;

  public YassSwerveSimRunner() {
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(60.0, 40.0)
            .withBrownoutVoltageVolts(6.8)
            .build();
    this.world =
        YapsNativeLoader.resolveLibraryPath()
            .map(lib -> YapsWorld.create(config, lib))
            .orElseGet(() -> YapsWorld.createHeadless(config));
    this.telemetry =
        YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS")
            .withBlueOriginCompact(7);
  }

  public YapsWorldSnapshot step(
      final double vxWorldMps, final double vyWorldMps, final double omegaRadPerSec) {
    world.setHolonomicDriveTarget(vxWorldMps, vyWorldMps, omegaRadPerSec);
    YapsWorldSnapshot snapshot = world.stepRobotPeriod();
    telemetry.publish(snapshot);
    return snapshot;
  }

  @Override
  public void close() {
    telemetry.close();
    world.close();
  }
}
```
{% endtab %}

{% tab title="Phoenix 6" %}
```java
package first.robot.sim;

import com.ctre.phoenix6.sim.TalonFXSimState;
import java.util.function.Supplier;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.NetworkTableInstance;
import yaps.adapters.wpilib.WpilibMotorControllerAdapter;
import yaps.adapters.wpilib.YapsAdvantageScopeTelemetry;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

public final class PhoenixSwerveSimRunner implements AutoCloseable {
  private final YapsWorld world;
  private final YapsAdvantageScopeTelemetry telemetry;
  private final Supplier<SwerveModuleVelocity[]> modules;

  public PhoenixSwerveSimRunner(
      final TalonFXSimState fl,
      final TalonFXSimState fr,
      final TalonFXSimState bl,
      final TalonFXSimState br,
      final Supplier<SwerveModuleVelocity[]> modules) {
    this.modules = modules;
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withPhoenixSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(60.0, 40.0)
            .withBrownoutVoltageVolts(6.8)
            // The order picks the module: front left, front right, back left, back right.
            .withHardwareAdapter(adapt("fl", fl))
            .withHardwareAdapter(adapt("fr", fr))
            .withHardwareAdapter(adapt("bl", bl))
            .withHardwareAdapter(adapt("br", br))
            .build();
    this.world =
        YapsNativeLoader.resolveLibraryPath()
            .map(lib -> YapsWorld.create(config, lib))
            .orElseGet(() -> YapsWorld.createHeadless(config));
    this.telemetry =
        YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS")
            .withBlueOriginCompact(7);
  }

  private static WpilibMotorControllerAdapter adapt(
      final String name, final TalonFXSimState simState) {
    return new WpilibMotorControllerAdapter(
        name,
        simState::getMotorVoltage,
        (posRad, velRadPerSec, busVolts, simTimeSec) -> {
          simState.setSupplyVoltage(busVolts);
          simState.setRawRotorPosition(posRad / (2.0 * Math.PI));
          simState.setRotorVelocity(velRadPerSec / (2.0 * Math.PI));
        });
  }

  public YapsWorldSnapshot simulationPeriodic() {
    // Same order as the adapters: front left, front right, back left, back right.
    SwerveModuleVelocity[] latest = modules.get();
    world.setDriveModuleAngles(
        latest[0].angle.getRadians(),
        latest[1].angle.getRadians(),
        latest[2].angle.getRadians(),
        latest[3].angle.getRadians());
    YapsWorldSnapshot snapshot = world.stepRobotPeriod();
    telemetry.publish(snapshot);
    return snapshot;
  }

  @Override
  public void close() {
    telemetry.close();
    world.close();
  }
}
```
{% endtab %}

{% tab title="REVLib" %}
```java
package first.robot.sim;

import com.revrobotics.sim.SparkMaxSim;
import java.util.function.Supplier;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.NetworkTableInstance;
import yaps.adapters.wpilib.WpilibMotorControllerAdapter;
import yaps.adapters.wpilib.YapsAdvantageScopeTelemetry;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

public final class RevSwerveSimRunner implements AutoCloseable {
  // YapsWorld publishes rotor state at 250 Hz.
  private static final double PUBLISH_PERIOD_SECONDS = 0.004;

  private final YapsWorld world;
  private final YapsAdvantageScopeTelemetry telemetry;
  private final Supplier<SwerveModuleVelocity[]> modules;

  public RevSwerveSimRunner(
      final SparkMaxSim fl,
      final SparkMaxSim fr,
      final SparkMaxSim bl,
      final SparkMaxSim br,
      final Supplier<SwerveModuleVelocity[]> modules) {
    this.modules = modules;
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withRevSwerve(SwerveWheelPreset.ANDYMARK_HIGRIP, 52.0, 0.56)
            .withWheelRadiusMeters(SwerveWheelPreset.ANDYMARK_HIGRIP.radiusMeters())
            .withDriveMotor(BrushlessMotorPreset.NEO_VORTEX)
            .withDriveCurrentLimits(60.0, 40.0)
            .withBrownoutVoltageVolts(6.8)
            // The order picks the module: front left, front right, back left, back right.
            .withHardwareAdapter(adapt("fl", fl))
            .withHardwareAdapter(adapt("fr", fr))
            .withHardwareAdapter(adapt("bl", bl))
            .withHardwareAdapter(adapt("br", br))
            .build();
    this.world =
        YapsNativeLoader.resolveLibraryPath()
            .map(lib -> YapsWorld.create(config, lib))
            .orElseGet(() -> YapsWorld.createHeadless(config));
    this.telemetry =
        YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS")
            .withBlueOriginCompact(7);
  }

  private static WpilibMotorControllerAdapter adapt(final String name, final SparkMaxSim sim) {
    return new WpilibMotorControllerAdapter(
        name,
        () -> sim.getAppliedOutput() * sim.getBusVoltage(),
        (posRad, velRadPerSec, busVolts, simTimeSec) -> {
          // iterate() updates the encoder and the applied output. It takes RPM when the SPARK uses
          // its default velocity conversion factor.
          double rotorRpm = velRadPerSec * 60.0 / (2.0 * Math.PI);
          sim.iterate(rotorRpm, busVolts, PUBLISH_PERIOD_SECONDS);
        });
  }

  public YapsWorldSnapshot simulationPeriodic() {
    // Same order as the adapters: front left, front right, back left, back right.
    SwerveModuleVelocity[] latest = modules.get();
    world.setDriveModuleAngles(
        latest[0].angle.getRadians(),
        latest[1].angle.getRadians(),
        latest[2].angle.getRadians(),
        latest[3].angle.getRadians());
    YapsWorldSnapshot snapshot = world.stepRobotPeriod();
    telemetry.publish(snapshot);
    return snapshot;
  }

  @Override
  public void close() {
    telemetry.close();
    world.close();
  }
}
```
{% endtab %}
{% endtabs %}

In the Phoenix 6 and REVLib tabs, `YapsWorld` reads each registered adapter's voltage at 1 kHz. It sends rotor position, rotor velocity and bus voltage back at 250 Hz. Don't call `setHolonomicDriveTarget(...)` on the same world, because it switches voltage mode off.

The `modules` supplier steers the robot. YAPS simulates the drive motors but not the steering motors, so choose the angles that fit your project:

* **You simulate the steering motors**: pass the measured module angles.
* **You don't**: pass the target angles your code sends to the modules. The simulated wheels turn to them at once.

If your code calls `optimize(...)`, pass the angles from after that call. Otherwise a reversed module pushes the wrong way.

**Check it:** In simulation, `snapshot.mujocoNativeActive()` returns `true` when the native library is present on your machine. In the vendor tabs, the simulated drive encoders count up when you command a positive voltage. With all modules at 90 degrees, the robot moves to its left.
{% endstep %}

{% step %}
### Drag `YAPS/RobotPoseBlueOrigin` onto AdvantageScope v27

Call `simulationPeriodic()` (or `step(...)`) every 20 ms robot tick, connect AdvantageScope v27 to NetworkTables 4, and drag `NT:/YAPS/RobotPoseBlueOrigin` onto the 3D Field tab.

**Check it:** Your robot sits flush on the carpet (`z = 0.0`) and moves smoothly when you command drive voltage or holonomic speed.
{% endstep %}
{% endstepper %}

## If it did not work

* **Odometry resets do not move the 3D physics chassis**: Call `world.setRobotPose(xMeters, yMeters, yawRad)` (or [`YapsMeasureAdapter.setRobotPose(...)`](../../api-reference/runtime-and-adapters.md)) whenever robot code resets odometry beyond your pose-sync threshold. This keeps the robot's current velocity.
* **The robot moves but the drive encoders stay at zero**: Register all four adapters with `.withHardwareAdapter(...)` before `.build()`, in the order front left, front right, back left, back right.
* **The robot drives forward but never sideways**: Call `world.setDriveModuleAngles(...)` before every `stepRobotPeriod()`. If you already do, log the angles. Measured angles stay at zero when nothing simulates the steering motors, so pass target angles instead.
* **Robot appears shifted by half a field**: Use `RobotPoseBlueOrigin` (`withBlueOriginCompact`) for Blue-origin season fields (such as 2026 REBUILT), or `RobotPose` (`withCenterOriginCompact`) for WPILib 2027 Center/Red Evergreen fields.
