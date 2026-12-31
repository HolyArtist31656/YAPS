---
description: A RobotSimConfig for a six-wheel tank drive, starting with the FIRST Kitbot.
icon: truck-monster
---

# TankRobotSimConfig

A [`RobotSimConfig`](robot-sim-config.md) for a tank drive with six wheels, of which the middle two are a little lower.

**Package:** `yaps.core.config`

**Extends:** [`RobotSimConfig`](robot-sim-config.md), with all of its options

**Used by:** [`SimWorldConfig`](sim-world-config.md)

## Defaults

The defaults are those of the AndyMark AM14U6 in the square size, the drive base of the FIRST Kitbot.

* **Drive motors**: Two CIMs per side, with the numbers of WPILib's `DCMotor.getCIM(1)`.
* **Gearing**: `8.45`.
* **Stator current limit**: `60 A` per motor.
* **Wheels**: `ANDYMARK_HIGRIP`, `6 in`.
* **Track width**: `550 mm`.

The mass is that of `RobotSimConfig`, so set your own with `withMass(...)`.

## Options

* **`withAxleSpacing(Distance)`**: From the middle axle to the front one, and to the rear one. Default `222.5 mm`.
* **`withCenterDrop(Distance)`**: How much lower the middle wheels are. Default `1.78 mm`. Zero gives six level wheels.
* **`withMotorsPerSide(int)`**: Motors on the gearbox of each side. Default `2`.
* **`withTreadStiffness(double)`**: Force in N that squashes one wheel and the carpet under it by 1 mm. Default `34`, which is a guess.
* **`withDriveAdapters(left, right)`**: The motors of your code, one per side. Pass the leader if a side has several.

## Match the turns of your robot

A tank drive has to drag its front and rear wheels sideways to turn. How hard that is depends on the weight they carry, and so on the drop and the tread stiffness. Nobody has measured the stiffness for YAPS yet.

1. Turn your real robot in place at a fixed voltage, and time ten turns.
2. Do the same in the simulation.
3. If the simulation turns too slowly, raise the tread stiffness. If it turns too fast, lower it.

## Ramps

The robot drives over ramps, such as the Bumps of `withSeasonField("rebuilt")`. The ground decides which wheels carry it. On the crest that is mostly the middle pair, and at the foot of a ramp the front and rear pairs. The middle pair also keeps the frame off the crest.

On an `HDPE` ramp, wheels keep 0.42 of their carpet grip, which is [an estimate](arena-field-config.md#fieldramp). At a low voltage and a steep angle to the ramp, a robot can turn and slide along it instead of crossing. Nobody has compared this with a real robot yet.

A CAD robot needs the right height of its origin, or its frame drags on the carpet. Set it with `RobotModel.withOriginHeightMeters(...)`.

## Limits

* Only robot `0` has the tank drive. Other robots drive like swerve robots.
* YAPS has no heating data for a CIM and uses that of a NEO. Treat the motor temperature as a guess.
* On flat carpet, the weight on each wheel does not follow small rocking between the front and rear wheels.
* Methods for swerve, such as `setFieldRelativeChassisSpeeds(...)` and `setModuleInputs(...)`, throw an `IllegalStateException` for this robot.

## Example

```java
TankRobotSimConfig robotConfig =
    new TankRobotSimConfig()
        .withMass(Kilograms.of(42));
SimWorld world = new SimWorld(new SimWorldConfig(robotConfig));
world.getRobot(0).setTankVoltages(Volts.of(6), Volts.of(6));
```

To drive with your motor controllers, use [`TankDriveSim`](tank-drive-sim.md).
