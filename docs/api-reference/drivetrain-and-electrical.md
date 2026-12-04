# Drivetrain and electrical

## `yaps.core.drivetrain`

* **`SwerveWheelPreset`**: Presets `BILLET_BLUE_NITRILE`, `BILLET_SPIKE_TREAD`, `COLSON_PERFORMA_FRESH`, `COLSON_PERFORMA_WORN`, and `ANDYMARK_HIGRIP`.
* **`AnisotropicFrictionCircleTireModel`**: Elliptical longitudinal and lateral tire-to-carpet grip limiter.
* **`DynamicLugreTireModel`**: Stateful 2D bristle friction model for transient slip and scrub torque.
* **`WeightTransferModel`**: 3D center-of-gravity load shift across all four swerve corners during acceleration and cornering.

## `yaps.core.electrical`

* **`LeadAcidBatteryModel`**: 2-RC Peukert lead-acid battery model (`step(loadCurrentAmps, dtSeconds)`, `terminalVoltageVolts()`, `stateOfCharge()`).
* **`BrushlessMotorPreset`**: Presets `KRAKEN_X60_FOC`, `KRAKEN_X60_TRAPEZOIDAL`, `KRAKEN_X44_FOC`, `NEO_VORTEX`, `NEO`, and `FALCON_500_FOC`.
* **`BrushlessMotorThermalModel`**: Zero-GC `stepVoltage(...)` and `stepTorqueCurrentFoc(...)` with stator/supply current limits and copper winding temperature rise.
* **`ThermalCircuitBreaker`**: SAE J553 thermal trip curve and `manualReset()`.
* **`WireGauge`**: Round-trip copper resistance by AWG gauge and temperature.

## `yaps.core.bus`

* **`CanBusProfile`**: `CAN_FD_SYSTEMCORE` and `CAN_CLASSIC` timing profiles.
* **`DeterministicCanBus`**: Priority-arbitrated CAN frame queue with deterministic bus utilization tracking.
* **`SubstepSimulationScheduler`**: Multi-rate 1 kHz physics, 250 Hz odometry, and 50 Hz robot loop scheduler.
