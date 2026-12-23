# Drivetrain and electrical

## `yaps.core.drivetrain`

* **`SwerveWheelPreset`**: Tread friction presets. `YapsWorld` limits each wheel with the static longitudinal and lateral values.
  * Spectrum 3847 pull-test values: `NEOPRENE_TREAD` (1.426), `BILLET_BLUE_NITRILE_PULL_TESTED` (1.542, before: `BILLET_BLUE_NITRILE_SPECTRUM`), `VEX_GRIP_V2` (1.916), and `PRINTED_TPU_90A` (2.106).
  * Engineering estimates: `BILLET_BLUE_NITRILE` (1.15, the default), `BILLET_SPIKE_TREAD`, `COLSON_PERFORMA_FRESH`, `COLSON_PERFORMA_WORN`, and `ANDYMARK_HIGRIP`.
* **`AnisotropicFrictionCircleTireModel`**: Elliptical longitudinal and lateral tire-to-carpet grip limiter. `limitToStaticGrip(...)` shortens a requested force to the edge of the ellipse and keeps its direction.
* **`DynamicLugreTireModel`**: Stateful 2D bristle friction model for transient slip and scrub torque. **Standalone:** `YapsWorld` does not run this model.
* **`WeightTransferModel`**: Load on each of the four wheels during acceleration and cornering. Lifted wheels carry zero, and the four loads always add up to the robot weight. `YapsWorld` uses it on every substep.

## `yaps.core.electrical`

* **`LeadAcidBatteryModel`**: 2-RC Peukert lead-acid battery model (`step(loadCurrentAmps, dtSeconds)`, `terminalVoltageVolts()`, `stateOfCharge()`). Resistance rises as the pack empties.
* **`LeadAcidBatteryPreset`**: Packs `COMPETITION` (default), `FRESH`, and `AGED`. Use `withInitialStateOfCharge(...)` to start a match on a partly used pack.
* **`BrushlessMotorPreset`**: Presets `KRAKEN_X60_FOC`, `KRAKEN_X60_TRAPEZOIDAL`, `KRAKEN_X44_FOC`, `KRAKEN_X44_TRAPEZOIDAL`, `MINION`, `NEO_VORTEX`, `NEO`, `NEO_2`, `FALCON_500_FOC`, and `FALCON_500_TRAPEZOIDAL`. Electrical constants match WPILib `DCMotor`. Thermal constants are estimates.
* **`BrushlessMotorThermalModel`**: Zero-GC `stepVoltage(...)` and `stepTorqueCurrentFoc(...)` with stator/supply current limits, copper loss heating the winding, and free-running loss heating the housing.
* **`ThermalCircuitBreaker`**: SAE J553 thermal trip curve and `manualReset()`. **Standalone:** `YapsWorld` does not run this model.
* **`WireGauge`**: Round-trip copper resistance by AWG gauge and temperature.

## `yaps.core.bus`

* **`CanBusProfile`**: `CAN_FD_SYSTEMCORE` and `CAN_CLASSIC` timing profiles.
* **`DeterministicCanBus`**: Priority-arbitrated CAN frame queue with deterministic bus utilization tracking.
* **`SubstepSimulationScheduler`**: Multi-rate 1 kHz physics, 250 Hz odometry, and 50 Hz robot loop scheduler.
