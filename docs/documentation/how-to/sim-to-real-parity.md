---
description: >-
  Fit feedforward gains to a robot log, measure how far the simulation is off,
  and test robot code on every push.
icon: chart-line
---

# How do I compare simulation with a robot log and run in CI?

Record a drive on the real robot, repeat it in simulation, and let YAPS calculate the difference. Then turn it into a JUnit test that runs on every push. **CI**, short for continuous integration, is a server that does this for you.

{% stepper %}
{% step %}
### Fit your robot's feedforward gains

Drive the real robot slowly faster and slowly slower, then in quick bursts. Export time, voltage and velocity from the log, for example as CSV from AdvantageScope. Put them into samples, in time order:

```java
List<SysIdFeedforwardFitter.Sample> samples =
    List.of(
        new SysIdFeedforwardFitter.Sample(0.00, 1.00, 0.40),
        new SysIdFeedforwardFitter.Sample(0.02, 1.10, 0.44)
        // ... all samples from your CSV file
        );
SysIdFeedforwardFitter.FeedforwardFit fit = SysIdFeedforwardFitter.fitFeedforward(samples);
```

The result holds three gains. `kS` is the voltage that overcomes friction, `kV` the voltage for one unit of speed, and `kA` the voltage for one unit of acceleration.

**Check it:** `fit.rSquared()` is above `0.98`. A value of `1` is a perfect fit.

**If it does not work:**

* **An `IllegalArgumentException`**: Use at least 5 samples, with times that increase.
* **A low `rSquared()`**: The log contains collisions or wheel slip. Cut them out.
{% endstep %}

{% step %}
### Score the simulation against the log

Send the logged commands to a `SimWorld` and record the same value as in the log. Both arrays need the same length, with one value per 20 ms loop:

```java
TelemetryParityEvaluator.ParityReport report =
    TelemetryParityEvaluator.evaluate(simulatedVoltage, loggedVoltage, 0.5, 1.5);
```

The last two numbers are your limits. The first is for the typical error (RMSE), and the second for the largest one.

**Check it:** `report.withinTolerance()` returns `true`.

**If it does not work:**

* **`report.meanBias()` is far from zero**: The whole curve is shifted. Check the mass, the gearing and the state of charge of the battery.
* **Only the largest error is high**: The two recordings start at different times. Align them first.
{% endstep %}

{% step %}
### Test robot code with collisions

A simulation is repeatable: the same code and the same seed give the same result on the same computer. So you can test it like any other code:

```java
package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;

class HubCollisionTest {
  private static double driveIntoHub() {
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig())
            .withSeasonField("rebuilt")
            .withNativeRequired(true);
    try (SimWorld world = new SimWorld(config)) {
      for (int loop = 0; loop < 150; loop++) {
        world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-3.0, 0.0, 0.0));
        world.simIterate();
      }
      return world.getSimPose().getX();
    }
  }

  @Test
  void hubStopsTheRobot() {
    assertTrue(driveIntoHub() > 3.65, "The robot drove through the Hub");
  }

  @Test
  void simulationIsRepeatable() {
    assertEquals(driveIntoHub(), driveIntoHub());
  }
}
```

**Check it:** `./gradlew test` passes, and takes only a few seconds. A test does not wait for real time.

**If it does not work:** `withNativeRequired(true)` throws an exception when MuJoCo is missing. Check that `build.gradle` has `wpi.java.configureTestTasks(test)`, as the WPILib template does.
{% endstep %}

{% step %}
### Run it on every push

Save this as `.github/workflows/test.yml`:

```yaml
name: Test
on: [push, pull_request]
jobs:
  test:
    runs-on: ubuntu-24.04
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-java@v5
        with:
          distribution: temurin
          java-version: "25"
      - run: ./gradlew test
```

**Check it:** The **Actions** tab of your repository on GitHub shows a green check mark.

**If it does not work:** `Permission denied` for `gradlew` means that Git does not know that it is a program. Run `git update-index --chmod=+x gradlew`, then commit.
{% endstep %}
{% endstepper %}

## Check the electrical models alone

[`ElectricalDeterminismCheck`](../../api-reference/standalone-models.md#electricaldeterminismcheck) runs a fixed pattern through the battery, motor and IMU models and returns a hash of the results:

```java
String digest =
    ElectricalDeterminismCheck.runDutyCycleProfile(robotConfig, Seconds.of(150)).digest();
```

Store the digest in a test. It changes when a YAPS update changes these models, or when you change your robot. It does not create a `SimWorld`, so it says nothing about motion or collisions.
