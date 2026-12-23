# Config and verification

Robot simulation configuration in `yaps.core.config` and tools in `yaps.core.verification` that check repeatability, fit feedforward gains and compare the simulation with your robot.

## `yaps.core.config.RobotSimulationConfig`

**Deprecated.** It keeps working, but new code should use [`RobotSimConfig`](sim-world.md#robotsimconfig).

Immutable `record` created via `RobotSimulationConfig.builder()`.

### Default electrical constants

* **`DEFAULT_DRIVE_STATOR_CURRENT_LIMIT_AMPS`** (`80.0`): Default per-motor stator current limit in amps.
* **`DEFAULT_DRIVE_SUPPLY_CURRENT_LIMIT_AMPS`** (`60.0`): Default per-motor supply current limit in amps.
* **`DEFAULT_BROWNOUT_VOLTAGE_VOLTS`** (`6.8`): Default SystemCore brownout throttling threshold in volts.
* **`DEFAULT_DRIVE_GEAR_RATIO`** (`6.75`): Default drive motor turns per wheel turn.
* **`DEFAULT_WHEEL_RADIUS_METERS`** (`0.0508`): Default drive wheel radius in meters.
* **`DEFAULT_CENTER_OF_MASS_HEIGHT_METERS`** (`0.154`): Default height of the center of mass above the carpet in meters.

### Builder methods

* **`withSeasonField(String fieldIdentifier)`** (`Builder`): Selects a `ServiceLoader` field pack by identifier, with its obstacles. In new code, use [`SimWorldConfig.withSeasonField(...)`](sim-world.md#simworldconfig).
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
* **`withHardwareAdapter(HardwareSimulationAdapter adapter)`** (`Builder`): Registers a vendor hardware simulation adapter. The first four drive the front left, front right, back left and back right modules, in that order. `YapsWorld` reads their voltage at 1 kHz and publishes rotor state to them at 250 Hz.
* **`build()`** (`RobotSimulationConfig`): Validates all limits and returns the immutable configuration.

### Vendor profiles

**Deprecated.** `DrivetrainVendorProfile` only selected the CAN bus. Use [`RobotSimConfig.withCanBus(...)`](sim-world.md#robotsimconfig) instead.

## `yaps.core.verification.SysIdFeedforwardFitter`

Finds the feedforward gains in `V = kS * sign(v) + kV * v + kA * a` with a least-squares fit. It does not read `.wpilog` files, so export the samples from your log first.

* **`Sample(double timestampSeconds, double voltageVolts, double velocityUnitsPerSecond)`**: One measurement. The velocity may be in rad/s, m/s or another unit, and the gains then use the same one.
* **`fitFeedforward(List<Sample> samples)`** (`FeedforwardFit`): Fits the gains to at least 5 samples in time order.
* **`FeedforwardFit`**: `kSVolts()`, `kVVoltsPerUnitVelocity()`, `kAVoltsPerUnitAcceleration()`, `rmseVolts()`, `rSquared()` and `sampleCount()`.

`WpilogSysIdCalibrator` is the deprecated name of this class.

## `yaps.core.verification.ElectricalDeterminismCheck`

Checks that the battery, motor and IMU models give the same numbers on every run. It feeds a fixed sine duty cycle to one motor model and loads the battery with four times that current. It does not create a `SimWorld`, so robot motion, contacts and game pieces are not checked.

* **`runDutyCycleProfile(RobotSimConfig config, Time duration)`** (`DutyCycleProfileResult`): Uses the battery, motor, current limits, IMU and seed of the robot.
* **`DutyCycleProfileResult`**: `stepCount()`, `finalBatteryVoltageVolts()`, `finalMotorTemperatureCelsius()`, and `digest()`, a 64-character SHA-256 hash of all values on the way.

`MatchReplayVerifier.runDeterministicMatch(config, durationSeconds)` is the deprecated version. It always uses `80 A` stator and `60 A` supply, so hashes that you stored stay valid.

## `yaps.core.verification.TelemetryParityEvaluator`

Compares simulated telemetry arrays against logged hardware traces.

* **`evaluate(double[] simulated, double[] hardware, double maxAllowedRmse, double maxAllowedPeakError)`**: Returns `ParityReport` with `rmse()`, `maxAbsError()`, `meanBias()`, and `withinTolerance()`.

## `yaps.core.nativebridge.PhysicsKernelConfig`

Settings of the native kernel, for code that loads its own MJCF with `NativePhysicsBridge.open(Path, PhysicsKernelConfig)`. `SimWorld` chooses them itself.

* **`new PhysicsKernelConfig()`**: Earth gravity, `1 ms` steps, room for `256` bodies and `128` actuators, and automatic threads.
* **`withSubstepSeconds(double)`** / **`withGravityMetersPerSecondSquared(double)`**: Physics step and gravity.
* **`withMaxBodies(int)`** / **`withMaxActuators(int)`** / **`withWorkerThreads(int)`** / **`withDeterministicSeed(long)`**: Memory, threads and seed.

Each method returns a changed copy, so use the returned object. `SimulationWorldConfig` is the deprecated version.
