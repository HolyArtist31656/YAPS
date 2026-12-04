# Getting started

This tutorial takes you from a fresh clone (or GitHub Codespace) to running the live MuJoCo 4.1.0 FFM test suite and a deterministic 150-second match replay.

## Before you start

* You need Java 25 and Gradle 9.4.1, or this repo's `.devcontainer` GitHub Codespace.
* You should know basic Java classes, methods, and builders.

{% stepper %}
{% step %}
### Build the native MuJoCo kernel

Configure and compile `yaps-native` against MuJoCo 4.1.0. Inside the YAPS GitHub Codespace, this step already runs during setup.

```sh
cmake -S yaps-native -B yaps-native/build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DYAPS_ENABLE_MUJOCO=ON \
  -DYAPS_MUJOCO_DIR="$HOME/.local/mujoco-4.1.0"
cmake --build yaps-native/build
ctest --test-dir yaps-native/build --output-on-failure
```

**Check it:** `ctest` prints `100% tests passed` and `yaps-native/build/libyaps_native.so` exists.
{% endstep %}

{% step %}
### Configure your robot with the fluent builder

Pick your drivetrain stack below. Each tab is a complete, standalone configuration class in `first.robot`.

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
        .withImu(BodyFrameImuPreset.PIGEON_TWO)
        .withDeterministicSeed(2026L)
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
        .withDriveMotor(BrushlessMotorPreset.NEO_VORTEX)
        .withImu(BodyFrameImuPreset.NAVX_MXP)
        .withDeterministicSeed(4096L)
        .build();
  }
}
```
{% endtab %}
{% endtabs %}

**Check it:** `config.vendorProfile()` returns your selected vendor profile, and `config.deterministicSeed()` matches the fixed number you passed.
{% endstep %}

{% step %}
### Run the full verification suite

Run Spotless, Checkstyle, Error Prone, NullAway, ArchUnit, JUnit 5, and Javadoc from the repo root.

```sh
gradle spotlessCheck checkstyleMain checkstyleTest test javadoc \
  -Dyaps.native.library="$PWD/yaps-native/build/libyaps_native.so"
```

**Check it:** Gradle prints `BUILD SUCCESSFUL` and all 39 tests pass, including live MuJoCo FFM kinematics and the 150-second SHA-256 replay test.
{% endstep %}
{% endstepper %}

## If it did not work

* **UnsatisfiedLinkError**: Confirm `-Dyaps.native.library` points to `libyaps_native.so` (Linux), `libyaps_native.dylib` (macOS), or `yaps_native.dll` (Windows).
* **Restricted FFM access error**: Add `--enable-native-access=ALL-UNNAMED` to your JVM arguments.
* **More fixes**: Check [Troubleshooting](../how-to/troubleshooting.md).
