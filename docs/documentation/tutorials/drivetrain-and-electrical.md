# Drivetrain, battery, and thermal motors

Real FRC robots lose grip when tires scrub on carpet and lose acceleration when battery voltage sags. YAPS couples tire traction, rotor back-EMF, stator and supply current limits, and motor heating on every physics substep.

## Swerve tire grip on FRC carpet

Different wheel treads produce different peak grip and slip drop-off. [`SwerveWheelPreset`](../../api-reference/drivetrain-and-electrical.md) ships presets for common FRC treads. Four use Spectrum 3847 pull-test values and the rest are estimates, as listed in the API reference.

![Anisotropic friction ellipse and longitudinal slip traction curves comparing Billet Blue Nitrile, Colson Fresh, and Colson Worn tires on FRC carpet](../.gitbook/assets/swerve-tire-friction-circle.png)

Notice two things in the plot above:

* **Elliptical grip**: Tires hold slightly more force straight ahead (`Fx`) than sideways (`Fy`).
* **Worn tread penalty**: Worn Colson wheels drop peak traction by roughly 22% compared to fresh wheels.

## Current limits, brownout throttling, and motor heating

[`RobotSimulationConfig.Builder`](../../api-reference/config-and-verification.md) configures per-motor stator and supply limits via `.withDriveCurrentLimits(statorAmps, supplyAmps)` (default `80 A` stator / `60 A` supply; `60 A` / `40 A` recommended for 4-motor competition swerve) plus `.withBrownoutVoltageVolts(6.8)`.

* **`LeadAcidBatteryModel`**: Tracks fast ohmic drop plus 2-RC polarization sag on an MK ES17-12 battery.
* **`BrushlessMotorThermalModel`**: Enforces stator and supply current caps, couples rotor back-EMF at high speed, and raises copper winding resistance as temperature climbs.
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
