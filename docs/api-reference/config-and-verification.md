# Config and verification

## `yaps.core.config.RobotSimulationConfig`

Immutable robot simulation configuration created via `RobotSimulationConfig.builder()`.

* **`withSeasonField(String fieldIdentifier)`**: Selects a `ServiceLoader` field pack by slug.
* **`withYassSwerve(SwerveWheelPreset wheel, double massKg, double trackMeters)`**: Configures YASS swerve defaults on standard CAN.
* **`withPhoenixSwerve(SwerveWheelPreset wheel, double massKg, double trackMeters)`**: Configures Phoenix swerve defaults on CAN FD.
* **`withRevSwerve(SwerveWheelPreset wheel, double massKg, double trackMeters)`**: Configures REV SPARK swerve defaults.
* **`withDriveMotor(BrushlessMotorPreset motor)`**: Sets the electro-thermal drive motor preset.
* **`withImu(BodyFrameImuPreset imu)`**: Sets the 6-axis IMU noise and bias preset.
* **`withDeterministicSeed(long seed)`**: Fixes the PRNG seed for bit-exact replay.
* **`withHardwareAdapter(HardwareSimulationAdapter adapter)`**: Registers a custom vendor hardware adapter.

## `yaps.core.verification.MatchReplayVerifier`

Runs a full 150-second deterministic match profile and hashes every tick's state stream.

* **`runDeterministicMatch(RobotSimulationConfig config, double durationSeconds)`**: Returns `ReplayVerificationResult` with tick count, final battery voltage, final motor temperature, and 64-character SHA-256 digest.

## `yaps.core.verification.TelemetryParityEvaluator`

Compares simulated telemetry arrays against logged hardware traces.

* **`evaluate(double[] simulated, double[] hardware, double maxAllowedRmse, double maxAllowedPeakError)`**: Returns `ParityReport` with `rmse()`, `maxAbsError()`, `meanBias()`, and `withinTolerance()`.
