# Config and verification

Robot simulation configuration in `yaps.core.config` and replay, parity, and SysId calibration tools in `yaps.core.verification`.

## `yaps.core.config.RobotSimulationConfig`

Immutable `record` created via `RobotSimulationConfig.builder()`.

### Default electrical constants

* **`DEFAULT_DRIVE_STATOR_CURRENT_LIMIT_AMPS`** (`80.0`): Default per-motor stator current limit in amps.
* **`DEFAULT_DRIVE_SUPPLY_CURRENT_LIMIT_AMPS`** (`60.0`): Default per-motor supply current limit in amps.
* **`DEFAULT_BROWNOUT_VOLTAGE_VOLTS`** (`6.8`): Default SystemCore brownout throttling threshold in volts.
* **`DEFAULT_DRIVE_GEAR_RATIO`** (`6.75`): Default drive motor turns per wheel turn.
* **`DEFAULT_WHEEL_RADIUS_METERS`** (`0.0508`): Default drive wheel radius in meters.
* **`DEFAULT_CENTER_OF_MASS_HEIGHT_METERS`** (`0.154`): Default height of the center of mass above the carpet in meters.

### Builder methods

* **`withSeasonField(String fieldIdentifier)`** (`Builder`): Selects a `ServiceLoader` field pack by identifier.
* **`withYassSwerve(SwerveWheelPreset wheel, double massKg, double trackMeters)`** (`Builder`): Configures YASS swerve defaults on standard CAN.
* **`withPhoenixSwerve(SwerveWheelPreset wheel, double massKg, double trackMeters)`** (`Builder`): Configures Phoenix 6 swerve defaults on CAN FD.
* **`withRevSwerve(SwerveWheelPreset wheel, double massKg, double trackMeters)`** (`Builder`): Configures REV SPARK swerve defaults.
* **`withDriveMotor(BrushlessMotorPreset motor)`** (`Builder`): Sets the electro-thermal drive motor preset.
* **`withDriveCurrentLimits(double statorCurrentLimitAmps, double supplyCurrentLimitAmps)`** (`Builder`): Sets per-motor stator and supply current limits for driving and braking.
* **`withBrownoutVoltageVolts(double brownoutVolts)`** (`Builder`): Sets the bus voltage floor where drive output throttles to prevent deep battery collapse.
* **`withDriveGearRatio(double motorTurnsPerWheelTurn)`** (`Builder`): Sets the drive gear ratio.
* **`withWheelRadiusMeters(double radiusMeters)`** (`Builder`): Sets the drive wheel radius. The wheel preset does not set it for you, so pass `wheel.radiusMeters()` for any wheel that is not 4 in.
* **`withCenterOfMassHeightMeters(double heightMeters)`** (`Builder`): Sets how high the robot's center of mass sits above the carpet. A tall robot with grippy tread lifts its wheels or falls over. See [when a robot tips](../documentation/tutorials/drivetrain-and-electrical.md#when-a-robot-tips).
* **`withBatteryPack(LeadAcidBatteryPreset pack)`** (`Builder`): Selects the battery pack. The default is `LeadAcidBatteryPreset.COMPETITION`.
* **`withImu(BodyFrameImuPreset imu)`** (`Builder`): Sets the 6-axis IMU noise and bias preset.
* **`withDeterministicSeed(long seed)`** (`Builder`): Fixes the PRNG seed for bit-exact replay.
* **`withGamePieceVariation(GamePieceVariationSpec variation)`** (`Builder`): Gives each arena ball its own mass and stiffness, sampled from the deterministic seed. The default is [`GamePieceVariationSpec.none()`](gamepiece-and-aerodynamics.md#gamepiecevariationspec).
* **`withHardwareAdapter(HardwareSimulationAdapter adapter)`** (`Builder`): Registers a vendor hardware simulation adapter. The first four drive the front left, front right, back left and back right modules, in that order.
* **`build()`** (`RobotSimulationConfig`): Validates all limits and returns the immutable configuration.

## `yaps.core.verification.WpilogSysIdCalibrator`

Ordinary-least-squares (OLS) feedforward fitter extracting `V = kS * sign(v) + kV * v + kA * a` gains from logged voltage/velocity traces using central-difference acceleration.

* **`SysIdSample(double timestampSeconds, double voltageVolts, double velocityRadPerSec)`**: Single logged sample point.
* **`fitFeedforward(List<SysIdSample> samples)`** (`SysIdCalibrationResult`): Fits feedforward constants without external matrix libraries.
* **`SysIdCalibrationResult(double kSVolts, double kVVoltsPerUnitVel, double kAVoltsPerUnitAccel, double rmseVolts, double rSquared, int sampleCount)`**: Fitted gains and goodness-of-fit diagnostics.

## `yaps.core.verification.MatchReplayVerifier`

Runs a full deterministic match profile and hashes every tick's state stream.

* **`runDeterministicMatch(RobotSimulationConfig config, double durationSeconds)`**: Returns `ReplayVerificationResult` with tick count, final battery voltage, final motor temperature, and 64-character SHA-256 digest.

## `yaps.core.verification.TelemetryParityEvaluator`

Compares simulated telemetry arrays against logged hardware traces.

* **`evaluate(double[] simulated, double[] hardware, double maxAllowedRmse, double maxAllowedPeakError)`**: Returns `ParityReport` with `rmse()`, `maxAbsError()`, `meanBias()`, and `withinTolerance()`.
