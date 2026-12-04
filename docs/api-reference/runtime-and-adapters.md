# Runtime and WPILib adapters

Public runtime facade in `yaps-core` and WPILib simulation bridge classes in `yaps-adapters`.

## Package `yaps.core.runtime`

* **`YapsWorld`**: Unified `AutoCloseable` simulation runtime wiring the MuJoCo 4.1.0 FFM bridge, 2-RC battery sag, drivetrain dynamics, aerodynamics, and sensor telemetry.
* **`YapsWorldSnapshot`**: Immutable tick snapshot carrying simulation time, 7-double AdvantageScope pose, bus voltage, total current draw, and native step count.

## Package `yaps.adapters.wpilib`

* **`WpilibMotorControllerAdapter`**: Functional adapter implementing `HardwareSimulationAdapter`. Reads commanded motor voltage via a supplier and pushes simulated rotor position (rad), velocity (rad/s), bus voltage (V), and winding temperature (C) back to WPILib, Phoenix 6, REVLib, or YAMS/YAGSL sim states.
* **`WpilibSwerveSimBridge`**: Coordinates four swerve module adapters around a `YapsWorld` instance, advancing physics on each `simulationPeriodic` tick and publishing 7-double AdvantageScope poses to a consumer callback.
* **`YapsNativeLoader`**: Resolves the platform-specific `yaps_native` shared library from `-Dyaps.native.library`, `YAPS_NATIVE_LIBRARY`, or `java.library.path` (including WPILib's extracted JNI directory).

## Native library resolution order

1. JVM system property `-Dyaps.native.library=/path/to/libyaps_native.so`
2. Environment variable `YAPS_NATIVE_LIBRARY`
3. Platform library search across `java.library.path` (`libyaps_native.so`, `yaps_native.dll`, or `libyaps_native.dylib`)

## Closed-loop drive control and arena walls

* **`YapsWorld.setHolonomicDriveTarget(vxWorldMps, vyWorldMps, omegaRadPerSec)`**: Tracks world-frame holonomic swerve velocities through a traction-limited MuJoCo 4.1.0 wrench (`xfrc_applied`) coupled to the 4 Kraken X60 motors and 2-RC battery model.
* **FRC perimeter walls**: `YapsWorld` builds 4 static perimeter walls (`wall_blue`, `wall_red`, `wall_south`, `wall_north`) from the active `SeasonFieldManifest` so the chassis collides with real arena boundaries.

## Maven repository

* **GitHub Pages Maven**: `https://holyartist31656.github.io/YAPS/maven/releases/` publishes `yaps:yaps-spi:0.1.0-SNAPSHOT`, `yaps:yaps-core:0.1.0-SNAPSHOT`, and `yaps:yaps-adapters:0.1.0-SNAPSHOT` on every push to `main`.
