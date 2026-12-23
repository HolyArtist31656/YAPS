# Check sim-to-real parity

Use [`ElectricalDeterminismCheck`](../../api-reference/config-and-verification.md) (Tier 4), [`TelemetryParityEvaluator`](../../api-reference/config-and-verification.md) (Tier 5), and [`SysIdFeedforwardFitter`](../../api-reference/config-and-verification.md) to check that the models are repeatable and to compare them with real robot data.

{% stepper %}
{% step %}
### Check that the electrical and IMU models are repeatable

Run the check twice with the same [`RobotSimConfig`](../../api-reference/sim-world.md#robotsimconfig) and compare the digests.

```java
String digest =
    ElectricalDeterminismCheck.runDutyCycleProfile(robot, Seconds.of(150)).digest();
```

This runs a fixed sine duty-cycle profile through the battery, drive motor and IMU models for 150 simulated seconds and hashes their outputs. It does not create a `SimWorld`, so it says nothing about robot motion, contacts or game pieces.

**Check it:** Both 64-character SHA-256 digests match character for character, and changing the seed or a current limit produces a different digest.
{% endstep %}

{% step %}
### Fit `kS`, `kV`, and `kA` feedforward gains from logged samples

`SysIdFeedforwardFitter` does not open `.wpilog` files. Export the time, voltage and velocity from your characterization run first, for example as CSV from AdvantageScope. Put them in `SysIdFeedforwardFitter.Sample` records, in time order, and call `SysIdFeedforwardFitter.fitFeedforward(samples)`.

```java
SysIdFeedforwardFitter.FeedforwardFit fit =
    SysIdFeedforwardFitter.fitFeedforward(samples);
```

**Check it:** `fit.rSquared()` exceeds `0.98` on clean quasistatic + dynamic sweeps and returns finite `kSVolts()`, `kVVoltsPerUnitVelocity()`, and `kAVoltsPerUnitAcceleration()` gains.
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
