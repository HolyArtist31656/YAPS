# Check sim-to-real parity

Use [`MatchReplayVerifier`](../../api-reference/config-and-verification.md) (Tier 4), [`TelemetryParityEvaluator`](../../api-reference/config-and-verification.md) (Tier 5), and [`WpilogSysIdCalibrator`](../../api-reference/config-and-verification.md) to verify deterministic replay and align your physics gains with real robot logs.

{% stepper %}
{% step %}
### Verify bit-exact 150-second match repeatability

Run `MatchReplayVerifier.runDeterministicMatch(config, 150.0)` twice with the same seed and compare `stateStreamDigest()`.

**Check it:** Both 64-character SHA-256 digests match character for character, and changing the seed produces a different digest.
{% endstep %}

{% step %}
### Fit `kS`, `kV`, and `kA` feedforward gains from logged samples

Collect timestamped voltage and velocity samples from a characterization run into `WpilogSysIdCalibrator.SysIdSample` records and call `WpilogSysIdCalibrator.fitFeedforward(samples)`.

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
