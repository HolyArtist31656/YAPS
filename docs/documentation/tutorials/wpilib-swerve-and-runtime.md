# WPILib swerve and YapsWorld runtime

Wire your WPILib 2027 robot project to `YapsWorld` using `yaps-adapters` and `vendordep/YAPS.json`.

Every step below targets SystemCore, Java 25, and the `first.robot` package layout.

## What you get

* **Unified simulation facade**: `YapsWorld` coordinates the native MuJoCo 4.1.0 FFM bridge, 2-RC battery sag, wheel traction, 3D projectile aerodynamics, and AdvantageScope poses in one call.
* **Vendor-neutral motor adapters**: `WpilibMotorControllerAdapter` connects Phoenix 6, REVLib, or YAMS/YAGSL simulation state callbacks without locking `yaps-core` to a single vendor SDK.
* **Automatic native loading**: `YapsNativeLoader` resolves `libyaps_native` from JVM properties, environment variables, or WPILib's extracted JNI library path.

## Setup steps

{% stepper %}
{% step %}
### Install the vendordep

Copy `vendordep/YAPS.json` into your robot project's `vendordeps/` folder. It registers `yaps-spi`, `yaps-core`, `yaps-adapters`, and the 4-OS `yaps-native` binaries.

Add `--enable-native-access=ALL-UNNAMED` to your simulation JVM args in `build.gradle` so Java 25 FFM can load the native library cleanly.
{% endstep %}

{% step %}
### Create YapsWorld and WpilibSwerveSimBridge

Build a `RobotSimulationConfig` and wrap `YapsWorld` inside `WpilibSwerveSimBridge`. Pick your vendor tab below for a complete, self-contained setup.

{% tabs %}
{% tab title="Phoenix 6" %}
```java
package first.robot.sim;

import com.ctre.phoenix6.sim.TalonFXSimState;
import java.util.List;
import yaps.adapters.wpilib.WpilibMotorControllerAdapter;
import yaps.adapters.wpilib.WpilibSwerveSimBridge;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.YapsWorld;

public final class SwerveSimRunner implements AutoCloseable {
  private final YapsWorld world;
  private final WpilibSwerveSimBridge bridge;

  public SwerveSimRunner(
      final TalonFXSimState fl,
      final TalonFXSimState fr,
      final TalonFXSimState bl,
      final TalonFXSimState br) {
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .robotMassKilograms(54.0)
            .swerveWheelPreset(SwerveWheelPreset.BILLET_NITRILE)
            .build();
    this.world = YapsNativeLoader.openWorld(config);
    this.bridge =
        new WpilibSwerveSimBridge(
            world,
            List.of(
                adapt("fl", fl),
                adapt("fr", fr),
                adapt("bl", bl),
                adapt("br", br)),
            pose7 -> {});
  }

  private static WpilibMotorControllerAdapter adapt(
      final String name, final TalonFXSimState simState) {
    return new WpilibMotorControllerAdapter(
        name,
        simState::getMotorVoltage,
        (posRad, velRadPerSec, busVolts, tempC) -> {
          simState.setSupplyVoltage(busVolts);
          simState.setRawRotorPosition(posRad / (2.0 * Math.PI));
          simState.setRotorVelocity(velRadPerSec / (2.0 * Math.PI));
        });
  }

  public void updatePeriodic(final double dtSeconds) {
    bridge.step(dtSeconds);
  }

  @Override
  public void close() {
    world.close();
  }
}
```
{% endtab %}

{% tab title="REVLib" %}
```java
package first.robot.sim;

import com.revrobotics.sim.SparkMaxSim;
import java.util.List;
import yaps.adapters.wpilib.WpilibMotorControllerAdapter;
import yaps.adapters.wpilib.WpilibSwerveSimBridge;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.YapsWorld;

public final class RevSwerveSimRunner implements AutoCloseable {
  private final YapsWorld world;
  private final WpilibSwerveSimBridge bridge;

  public RevSwerveSimRunner(
      final SparkMaxSim fl,
      final SparkMaxSim fr,
      final SparkMaxSim bl,
      final SparkMaxSim br) {
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .robotMassKilograms(54.0)
            .swerveWheelPreset(SwerveWheelPreset.BILLET_NITRILE)
            .build();
    this.world = YapsNativeLoader.openWorld(config);
    this.bridge =
        new WpilibSwerveSimBridge(
            world,
            List.of(
                adapt("fl", fl),
                adapt("fr", fr),
                adapt("bl", bl),
                adapt("br", br)),
            pose7 -> {});
  }

  private static WpilibMotorControllerAdapter adapt(
      final String name, final SparkMaxSim sim) {
    return new WpilibMotorControllerAdapter(
        name,
        () -> sim.getAppliedOutput() * sim.getBusVoltage(),
        (posRad, velRadPerSec, busVolts, tempC) -> {
          sim.setBusVoltage(busVolts);
          sim.setPosition(posRad / (2.0 * Math.PI));
          sim.setVelocity((velRadPerSec * 60.0) / (2.0 * Math.PI));
        });
  }

  public void updatePeriodic(final double dtSeconds) {
    bridge.step(dtSeconds);
  }

  @Override
  public void close() {
    world.close();
  }
}
```
{% endtab %}
{% endtabs %}
{% endstep %}

{% step %}
### Step from simulationPeriodic

Call `bridge.step(0.020)` inside `simulationPeriodic()`. YAPS subdivides the 20 ms robot loop into deterministic 1 kHz physics substeps and pushes updated rotor position, velocity, bus voltage, and AdvantageScope 7-double poses on every tick.
{% endstep %}
{% endstepper %}

## Next steps

* Read the full class contracts in [Runtime and WPILib adapters](../../api-reference/runtime-and-adapters.md).
* Compare your simulated logs against real match logs in [Check sim-to-real parity](../how-to/sim-to-real-parity.md).
