---
description: The wheel treads and batteries that YAPS knows, with their grip values.
icon: tire
---

# SwerveWheelPreset and LeadAcidBatteryPreset

Ready-made numbers for [`RobotSimConfig`](robot-sim-config.md).

## SwerveWheelPreset

**Package:** `yaps.core.drivetrain`

The number is the static friction coefficient along the wheel. A higher number means more grip.

**From pull tests**, in which Team Spectrum 3847 measured the force on carpet:

* **`NEOPRENE_TREAD`** (`1.426`): Black tread, as sold with SDS modules.
* **`BILLET_BLUE_NITRILE_PULL_TESTED`** (`1.542`): Blue nitrile tread.
* **`VEX_GRIP_V2`** (`1.916`): VEX GRIP V2 tread.
* **`PRINTED_TPU_90A`** (`2.106`): 3D-printed tread.

**Estimates**, without a measurement:

* **`BILLET_BLUE_NITRILE`** (`1.15`): The default. A careful value for the blue nitrile tread.
* **`BILLET_SPIKE_TREAD`** (`1.65`): Molded lugs that hook into the carpet.
* **`COLSON_PERFORMA_FRESH`** (`0.95`) and **`COLSON_PERFORMA_WORN`** (`0.65`): Colson wheels.
* **`ANDYMARK_HIGRIP`** (`0.98`): A 6 in wheel. Its radius is `0.0762 m`.

All others are 4 in wheels. A preset also sets the wheel radius. If yours differs, call `withWheelRadius(...)` after `withWheel(...)`.

For your own tread, measure the force at which the robot starts to slide, divide it by the weight of the robot, and pick the closest preset.

## LeadAcidBatteryPreset

**Package:** `yaps.core.electrical`

* **`COMPETITION`**: The default. A battery as teams use it at events, fitted to 49 match logs of one team.
* **`FRESH`**: A new battery. Its voltage falls less during long loads.
* **`AGED`**: An old battery with more resistance. It starts at `95%` charge.
* **`withInitialStateOfCharge(double)`**: The same battery at another charge, from `0` to `1`.

## Example

```java
RobotSimConfig robotConfig =
    new RobotSimConfig()
        .withWheel(SwerveWheelPreset.NEOPRENE_TREAD)
        .withWheelRadius(Inches.of(1.95)) // worn down a little
        .withBattery(LeadAcidBatteryPreset.AGED.withInitialStateOfCharge(0.8));
```
