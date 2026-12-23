---
description: >-
  Why the voltage falls when you drive hard, what the two current limits do, and
  how hot the motors get.
icon: car-battery
---

# Battery, motors and brownouts

Every motor on the robot shares one battery. When all of them pull at once, the voltage falls, and every motor gets weaker. YAPS simulates this chain for the four drive motors.

## The battery sags

A battery is not a perfect source. The more current you take, the lower its voltage. This is called **sag**. Most of it comes at once, some of it builds up over seconds, and it gets worse as the battery empties.

[`LeadAcidBatteryPreset`](../../api-reference/wheel-and-battery-presets.md#leadacidbatterypreset) has three batteries:

* **`COMPETITION`**: A battery as teams use it at events. This is the default.
* **`FRESH`**: A new one.
* **`AGED`**: An old one from the practice cart. Try your autonomous with it.

`withInitialStateOfCharge(0.7)` starts with a battery that is `70%` full.

## A brownout protects the robot

Below a certain voltage, the SystemCore switches the motors off so that it does not turn off itself. This is a **brownout**. YAPS makes the drive motors weaker as the voltage gets close to `6.8 V`, and stops them there. Change the value with `withBrownoutVoltage(...)`.

`world.isBrownedOut()` tells you when it happens. In AdvantageScope, plot `BatteryVoltageVolts` and `BrownedOut`.

## Two current limits, two jobs

* **Stator current** flows inside the motor and makes its torque. Its limit sets how hard the robot can push, and how hot the motor gets.
* **Supply current** comes out of the battery. Its limit sets how far the voltage falls.

At low speed, a motor turns a small supply current into a large stator current. So at the start of a sprint, the stator limit counts. At high speed, the supply limit counts.

The defaults are `80 A` stator and `60 A` supply per motor. In a simulated test of 160 seconds with constant ramming, they pulled the battery down to `6.5 V` and heated the motors to `103 C`. With `60 A` and `45 A`, it stayed above `7.3 V` and below `85 C`.

## A fast motor pushes less

A spinning motor is also a generator. It makes a voltage against the battery, called **back-EMF**, and this grows with speed. At full speed, almost nothing is left to push with. That is why a robot reaches its top speed slowly.

While braking, the motors send current back. `SupplyCurrentAmps` can then be negative.

## Motors get hot

Current heats the copper in the motor. Hot copper has more resistance, so the same current makes even more heat. The topic `PeakMotorTempCelsius` shows the hottest drive motor, at `TelemetryVerbosity.HIGH`.

The electrical values of each motor match WPILib's `DCMotor`. How fast motors heat up is an estimate. Set another one with `withMotorThermal(...)`.

## What YAPS leaves out

* **Mechanisms**: Only the four drive motors load the battery. Arms, shooters and compressors do not.
* **Breakers**: No breaker trips. [`ThermalCircuitBreaker`](../../api-reference/standalone-models.md#drivetrain-and-electrical-models) is a separate model that you can run yourself.
* **Other robots**: Only robot `0` has motors and a battery. The others have the same grip but no electrical limits.
