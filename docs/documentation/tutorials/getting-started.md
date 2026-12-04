# Getting started

This tutorial walks you from a clean checkout to running a deterministic 150-second FRC match simulation and checking its SHA-256 replay digest.

## Before you start

* You need Java 25 and Gradle 9.4.1 (or a GitHub Codespace using this repo's `.devcontainer`).
* You need basic Java familiarity (classes, methods, and builders).

{% stepper %}
{% step %}
### Build the native MuJoCo kernel

Build `yaps-native` against MuJoCo 4.1.0 so Java 25 FFM can call the physics engine.

```sh
cmake -S yaps-native -B yaps-native/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build yaps-native/build
ctest --test-dir yaps-native/build --output-on-failure
```

**Check it:** `ctest` prints `100% tests passed` and `yaps-native/build/libyaps_native.so` exists.
{% endstep %}

{% step %}
### Configure your robot with the fluent builder

Create a `RobotSimulationConfig` using the YAMS-style builder. Choose `withYassSwerve`, `withPhoenixSwerve`, or `withRevSwerve`.

```java
RobotSimulationConfig config =
    RobotSimulationConfig.builder()
        .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
        .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
        .withImu(BodyFrameImuPreset.PIGEON_TWO)
        .withDeterministicSeed(1337L)
        .build();
```

**Check it:** `config.vendorProfile()` matches your drivetrain stack and `config.deterministicSeed()` is `1337L`.
{% endstep %}

{% step %}
### Run the verification suite

Run Spotless, Checkstyle, JUnit 5, and Javadoc from the repo root.

```sh
gradle spotlessCheck checkstyleMain checkstyleTest test javadoc \
  -Dyaps.native.library="$PWD/yaps-native/build/libyaps_native.so"
```

**Check it:** Gradle finishes with `BUILD SUCCESSFUL` and all unit, FFM, and 150-second replay tests pass.
{% endstep %}
{% endstepper %}

## If it did not work

* **UnsatisfiedLinkError**: Check that `-Dyaps.native.library` points to the exact path of `libyaps_native.so` (or `.dll` / `.dylib`).
* **Restricted FFM warning**: Pass `--enable-native-access=ALL-UNNAMED` to your JVM arguments.
* **More fixes**: See [Troubleshooting](../how-to/troubleshooting.md).
