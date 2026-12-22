# Getting started

You can use YAPS in two ways: drop the prebuilt vendordep into a WPILib 2027 robot project (zero C++ tools needed), or build the repository from source.

## Before you start

* You need Java 25 (bundled with WPILib 2027).
* You should know basic Java classes, methods, and builders.
* If you only want to simulate a WPILib robot project, copy `vendordep/YAPS.json` into your project's `vendordeps/` folder and jump to [WPILib swerve and YapsWorld runtime](wpilib-swerve-and-runtime.md). GradleRIO downloads `yaps_native` and MuJoCo 4.1.0 for Windows, macOS, and Linux automatically.

{% stepper %}
{% step %}
### Build the native MuJoCo kernel (contributors only)

If you are editing YAPS itself, compile `yaps-native` against MuJoCo 4.1.0. Inside the YAPS GitHub Codespace, this step runs automatically during container setup.

```sh
cmake -S yaps-native -B yaps-native/build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DYAPS_ENABLE_MUJOCO=ON \
  -DYAPS_MUJOCO_DIR="$HOME/.local/mujoco-4.1.0"
cmake --build yaps-native/build
ctest --test-dir yaps-native/build --output-on-failure
```

**Check it:** `ctest` prints `100% tests passed` and `yaps-native/build` contains `libyaps_native.so` (Linux), `libyaps_native.dylib` (macOS), or `yaps_native.dll` (Windows).
{% endstep %}

{% step %}
### Configure your robot with the fluent builder

Pick your drivetrain stack below. Each tab is a complete configuration class in `first.robot` with stator and supply current limits (`60 A` stator, `40 A` supply) and a `6.8 V` SystemCore brownout threshold.

{% tabs %}
{% tab title="YASS Swerve" %}
```java
package first.robot;

import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.sensors.BodyFrameImuPreset;

public final class RobotSimulationSetup {
  private RobotSimulationSetup() {}

  public static RobotSimulationConfig createConfig() {
    return RobotSimulationConfig.builder()
        .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
        .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
        .withDriveCurrentLimits(60.0, 40.0)
        .withBrownoutVoltageVolts(6.8)
        .withImu(BodyFrameImuPreset.PIGEON_TWO)
        .withDeterministicSeed(1337L)
        .build();
  }
}
```
{% endtab %}

{% tab title="Phoenix Swerve" %}
```java
package first.robot;

import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.sensors.BodyFrameImuPreset;

public final class RobotSimulationSetup {
  private RobotSimulationSetup() {}

  public static RobotSimulationConfig createConfig() {
    return RobotSimulationConfig.builder()
        .withPhoenixSwerve(SwerveWheelPreset.COLSON_PERFORMA_FRESH, 58.0, 0.62)
        .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
        .withDriveCurrentLimits(60.0, 40.0)
        .withBrownoutVoltageVolts(6.8)
        .withImu(BodyFrameImuPreset.PIGEON_TWO)
        .withDeterministicSeed(2027L)
        .build();
  }
}
```
{% endtab %}

{% tab title="REV Swerve" %}
```java
package first.robot;

import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.sensors.BodyFrameImuPreset;

public final class RobotSimulationSetup {
  private RobotSimulationSetup() {}

  public static RobotSimulationConfig createConfig() {
    return RobotSimulationConfig.builder()
        .withRevSwerve(SwerveWheelPreset.ANDYMARK_HIGRIP, 52.0, 0.56)
        .withWheelRadiusMeters(SwerveWheelPreset.ANDYMARK_HIGRIP.radiusMeters())
        .withDriveMotor(BrushlessMotorPreset.NEO_VORTEX)
        .withDriveCurrentLimits(60.0, 40.0)
        .withBrownoutVoltageVolts(6.8)
        .withImu(BodyFrameImuPreset.NAVX_MXP)
        .withDeterministicSeed(4096L)
        .build();
  }
}
```
{% endtab %}
{% endtabs %}

**Check it:** `config.driveStatorCurrentLimitAmps()` returns `60.0` and `config.driveSupplyCurrentLimitAmps()` returns `40.0`.
{% endstep %}

{% step %}
### Run the verification suite (contributors only)

If you changed YAPS itself, run Spotless, Checkstyle, Error Prone, NullAway, ArchUnit, JUnit 5, and Javadoc from the repository root.

```sh
./gradlew spotlessCheck checkstyleMain checkstyleTest test javadoc \
  -Dyaps.native.library="$PWD/yaps-native/build/libyaps_native.so"
```

**Check it:** Gradle prints `BUILD SUCCESSFUL` across `yaps-spi`, `yaps-core`, and `yaps-adapters`.
{% endstep %}
{% endstepper %}

## If it did not work

* **`IllegalArgumentException: Cannot open library` on Windows**: Start the simulation with `./gradlew simulateJava` or **WPILib: Simulate Robot Code**. GradleRIO then finds `mujoco.dll` and `yaps_native.dll` for you.
* **Restricted FFM access warning or error**: Add `--enable-native-access=ALL-UNNAMED` to your simulation JVM arguments.
* **More fixes**: Check [Troubleshooting](../how-to/troubleshooting.md).
