# Check sim-to-real parity

Use `MatchReplayVerifier` (Tier 4) and `TelemetryParityEvaluator` (Tier 5) to prove your simulation is repeatable and matches real robot logs.

{% stepper %}
{% step %}
### Verify bit-exact 150-second match repeatability

Run `MatchReplayVerifier.runDeterministicMatch(config, 150.0)` twice with the same seed and compare `stateStreamDigest()`.

**Check it:** Both 64-character SHA-256 digests match character for character, and changing the seed produces a different digest.
{% endstep %}

{% step %}
### Score simulated traces against hardware logs

Pass aligned simulated and real-robot arrays into `TelemetryParityEvaluator.evaluate(...)` with your target RMSE and peak-error limits.

```java
TelemetryParityEvaluator.ParityReport report =
    TelemetryParityEvaluator.evaluate(simVoltage, hardwareVoltage, 0.15, 0.30);
```

**Check it:** `report.withinTolerance()` returns `true` when both `report.rmse()` and `report.maxAbsError()` stay under your limits.
{% endstep %}
{% endstepper %}
