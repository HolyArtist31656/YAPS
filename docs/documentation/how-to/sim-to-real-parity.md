# Check sim-to-real parity

Use [`MatchReplayVerifier`](../../api-reference/config-and-verification.md) (Tier 4), [`TelemetryParityEvaluator`](../../api-reference/config-and-verification.md) (Tier 5), and [`WpilogSysIdCalibrator`](../../api-reference/config-and-verification.md) to check that the models are repeatable and to compare them with real robot data.

{% stepper %}
{% step %}
### Check that the electrical and IMU models are repeatable

Run `MatchReplayVerifier.runDeterministicMatch(config, 150.0)` twice with the same seed and compare `stateStreamDigest()`.

This runs a fixed sine duty-cycle profile through the battery, drive motor and IMU models for 150 simulated seconds and hashes their outputs. It does not step a `YapsWorld`, so it says nothing about robot motion, contacts or game pieces.

**Check it:** Both 64-character SHA-256 digests match character for character, and changing the seed produces a different digest.
{% endstep %}

{% step %}
### Fit `kS`, `kV`, and `kA` feedforward gains from logged samples

`WpilogSysIdCalibrator` does not open `.wpilog` files. Export the time, voltage and velocity from your characterization run first, for example as CSV from AdvantageScope. Put them in `WpilogSysIdCalibrator.SysIdSample` records, in time order, and call `WpilogSysIdCalibrator.fitFeedforward(samples)`.

```java
WpilogSysIdCalibrator.SysIdCalibrationResult fit =
    WpilogSysIdCalibrator.fitFeedforward(samples);
```

**Check it:** `fit.rSquared()` exceeds `0.98` on clean quasistatic + dynamic sweeps and returns finite `kSVolts()`, `kVVoltsPerUnitVel()`, and `kAVoltsPerUnitAccel()` gains.
{% endstep %}

{% step %}
### Score simulated traces against hardware logs

Pass time-aligned simulated and real-robot arrays into `TelemetryParityEvaluator.evaluate(...)` with your target RMSE and peak-error limits.

```java
TelemetryParityEvaluator.ParityReport report =
    TelemetryParityEvaluator.evaluate(simVoltage, hardwareVoltage, 0.15, 0.30);
```

**Check it:** `report.withinTolerance()` returns `true` when both `report.rmse()` and `report.maxAbsError()` stay under your limits.
{% endstep %}
{% endstepper %}
