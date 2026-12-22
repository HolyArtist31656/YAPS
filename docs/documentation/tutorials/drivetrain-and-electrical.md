# Drivetrain, battery, and thermal motors

Real FRC robots lose grip when tires scrub on carpet and lose acceleration when battery voltage sags. YAPS couples tire traction, rotor back-EMF, stator and supply current limits, and motor heating on every physics substep.

## Swerve tire grip on FRC carpet

Different wheel treads produce different peak grip and slip drop-off. [`SwerveWheelPreset`](../../api-reference/drivetrain-and-electrical.md) ships presets for common FRC treads. Four use Spectrum 3847 pull-test values and the rest are estimates, as listed in the API reference.

![Anisotropic friction ellipse and longitudinal slip traction curves comparing Billet Blue Nitrile, Colson Fresh, and Colson Worn tires on FRC carpet](../.gitbook/assets/swerve-tire-friction-circle.png)

Notice two things in the plot above:

* **Elliptical grip**: Tires hold slightly more force straight ahead (`Fx`) than sideways (`Fy`).
* **Worn tread penalty**: Worn Colson wheels drop peak traction by roughly 22% compared to fresh wheels.

`YapsWorld` applies this limit to each wheel separately. A robot that drives and turns at the same time shares its grip between both.

## When a robot tips

The tires push at the carpet, but the robot's weight acts at its **center of mass**, the balance point of the whole robot. When you accelerate, load moves to the rear wheels. When you brake, it moves to the front wheels.

A robot starts to tip when its acceleration passes this value, where `9.8` is gravity in m/s^2:

`9.8 * (half the wheel spacing) / (center of mass height)`

For wheels `0.60 m` apart and a height of `0.45 m`, that is `6.5 m/s^2`. Grippy tread can reach that. At the default height of `0.154 m` the limit is `19 m/s^2`, so a normal robot slips first.

Set your robot's value from CAD:

```java
RobotSimulationConfig config =
    RobotSimulationConfig.builder()
        .withYassSwerve(SwerveWheelPreset.VEX_GRIP_V2, 56.0, 0.60)
        .withDriveCurrentLimits(120.0, 70.0)
        .withCenterOfMassHeightMeters(0.45)
        .build();
```

**Check it:** Open this robot with `YapsWorld.create(...)` and command `3.5 m/s` from a stop. The front wheels lift off the carpet. With `0.154` they stay down. If nothing lifts, check that you did not use `createHeadless(...)`, which has no 3D motion.

## Current limits, brownout throttling, and motor heating

[`RobotSimulationConfig.Builder`](../../api-reference/config-and-verification.md) configures per-motor stator and supply limits via `.withDriveCurrentLimits(statorAmps, supplyAmps)` (default `80 A` stator / `60 A` supply; `60 A` / `40 A` recommended for 4-motor competition swerve) plus `.withBrownoutVoltageVolts(6.8)`.

* **`LeadAcidBatteryModel`**: Tracks fast ohmic drop plus 2-RC polarization sag on an MK ES17-12 battery.
* **`BrushlessMotorThermalModel`**: Enforces stator and supply current caps, couples rotor back-EMF at high speed, returns current to the battery while braking, and raises copper winding resistance as temperature climbs.
* **Why `60 A` / `40 A`**: In a 160-second test with nonstop ramming, `80 A` / `60 A` pulled the battery down to `6.5 V` and heated the motors to `103 C`. With `60 A` / `45 A` it stayed above `7.3 V` and below `85 C`.
* **Brownout protection**: When terminal voltage dips to `brownoutVoltageVolts`, `world.isBrownedOut()` reports `true` and YAPS throttles drive output to prevent unrealistic sub-5 V collapse.

![150-second match simulation showing MK ES17-12 terminal voltage sagging under load bursts and Kraken X60 FOC winding temperature rising steadily](../.gitbook/assets/battery-sag-and-motor-thermal.png)

## Complete example

This class steps a fresh competition battery and a `60 A / 40 A` current-limited Kraken X60 FOC drive motor over a 20 ms robot tick.

```java
package first.robot;

import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.core.electrical.LeadAcidBatteryModel;
import yaps.core.electrical.MotorElectricalState;

public final class ElectricalStepExample {
  private ElectricalStepExample() {}

  public static double stepDriveLoad(final double commandedVolts, final double rotorRadPerSec) {
    LeadAcidBatteryModel battery =
        new LeadAcidBatteryModel(0.015, 0.008, 2.5, 0.012, 45.0, 1.0, 22.0);
    BrushlessMotorThermalModel motor =
        new BrushlessMotorThermalModel(BrushlessMotorPreset.KRAKEN_X60_FOC, 60.0, 40.0, 22.0);
    MotorElectricalState state = new MotorElectricalState();

    double busVolts = battery.terminalVoltageVolts();
    motor.stepVoltage(commandedVolts, busVolts, rotorRadPerSec, 0.02, state);
    double totalCurrentAmps = 4.0 * Math.abs(state.supplyCurrentAmps()) + 6.0;
    return battery.step(totalCurrentAmps, 0.02);
  }
}
```

**Check it:** `Math.abs(state.supplyCurrentAmps())` stays capped near `40.0 A`, terminal voltage sags realistically without collapsing below `6.8 V`, and `state.windingTemperatureCelsius()` rises above `22.0`.
