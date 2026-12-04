# Drivetrain, battery, and thermal motors

Real FRC robots lose grip when tires scrub on carpet and lose speed when battery voltage sags. YAPS couples both effects on every physics tick.

## Swerve tire grip on FRC carpet

Different wheel treads produce different peak grip and different slip drop-off. `SwerveWheelPreset` ships with calibrated presets for Billet Blue Nitrile, Colson Performa (fresh and worn), Billet Spike Tread, and AndyMark HiGrip.

![Anisotropic friction ellipse and longitudinal slip traction curves comparing Billet Blue Nitrile, Colson Fresh, and Colson Worn tires on FRC carpet](../.gitbook/assets/swerve-tire-friction-circle.png)

Notice two things in the plot above:

* **Elliptical grip**: Tires hold slightly more force straight ahead (`Fx`) than sideways (`Fy`).
* **Worn tread penalty**: Worn Colson wheels drop peak traction by roughly 22% compared to fresh wheels.

## Coupled 2-RC battery sag and motor heating

`LeadAcidBatteryModel` tracks both fast surface-charge recovery and slow concentration polarization on a competition MK ES17-12 battery. `BrushlessMotorThermalModel` updates copper winding resistance as the motor heats up.

![150-second match simulation showing MK ES17-12 terminal voltage sagging under load bursts and Kraken X60 FOC winding temperature rising steadily](../.gitbook/assets/battery-sag-and-motor-thermal.png)

## Complete example

This snippet steps a fresh competition battery and a Kraken X60 FOC drive motor together over a 20 ms robot tick.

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
        new BrushlessMotorThermalModel(BrushlessMotorPreset.KRAKEN_X60_FOC, 80.0, 60.0, 22.0);
    MotorElectricalState state = new MotorElectricalState();

    double busVolts = battery.terminalVoltageVolts();
    motor.stepVoltage(commandedVolts, busVolts, rotorRadPerSec, 0.02, state);
    double totalCurrentAmps = 4.0 * Math.abs(state.supplyCurrentAmps()) + 8.0;
    return battery.step(totalCurrentAmps, 0.02);
  }
}
```

**Check it:** Under heavy drive current, `battery.step(...)` returns a lower terminal voltage than `battery.terminalVoltageVolts()` and `state.windingTemperatureCelsius()` rises above `22.0`.
