---
description: Describes your robot, with mass, wheels, motors, current limits and battery.
icon: robot
---

# RobotSimConfig

The numbers of your robot. Every option has a default, so set only what you know.

**Package:** `yaps.core.config`

**Used by:** [`SimWorldConfig`](sim-world-config.md)

## Constructor

* **`new RobotSimConfig()`**: A `56 kg` swerve robot with Kraken X60 motors.

There is no `build()`. A world copies the values when you create it, so later changes only affect new worlds. A value that makes no sense throws a `RobotSimConfigurationException` that names the method to fix.

## Chassis and wheels

* **`withMass(Mass)`**: Robot with bumpers and battery. Default `56 kg`.
* **`withTrackWidth(Distance)`**: Distance between the left and right wheels. The front and rear wheels get the same distance. Default `0.60 m`.
* **`withWheel(SwerveWheelPreset)`**: Grip and radius of the wheels. Default `BILLET_BLUE_NITRILE`. See [the list](wheel-and-battery-presets.md).
* **`withWheelRadius(Distance)`**: Another radius, for example for worn tread. Call it after `withWheel(...)`.
* **`withCenterOfMassHeight(Distance)`**: Height of the balance point above the carpet. Default `0.154 m`. It decides [when a robot tips](../documentation/understanding/tires-traction-and-weight-transfer.md#when-a-robot-tips).
* **`withRobotModel(RobotModel)`**: Your own robot from an MJCF file, in place of the box. See [`RobotModel`](robot-model.md).

## Motors and battery

* **`withDriveMotor(DCMotor)`**: Drive motor of one module. Default `DCMotor.getKrakenX60Foc(1)`.
* **`withGearing(double)`**: Motor turns per wheel turn. Default `6.75`.
* **`withStatorCurrentLimit(Current)`**: Limit of the current inside each motor. Default `80 A`.
* **`withSupplyCurrentLimit(Current)`**: Limit of the current from the battery, per motor. Default `60 A`.
* **`withMotorThermal(MotorThermalPreset)`**: How fast the motor heats up. By default, YAPS uses the known motor with the closest stall torque.
* **`withBattery(LeadAcidBatteryPreset)`**: Default `COMPETITION`. See [the list](wheel-and-battery-presets.md#leadacidbatterypreset).
* **`withBrownoutVoltage(Voltage)`**: Battery voltage at which the drive and mechanism motors stop. Default `6.8 V`.
* **`withDriveAdapters(frontLeft, frontRight, backLeft, backRight)`**: Connects four [`MotorSimAdapter`](motor-sim-adapter.md) objects. YAPS then reads their voltages 1000 times and writes their encoders 250 times per second.
* **`withMechanisms(MechanismActuator...)`**: The motors of the joints in your `RobotModel`, usually [`MechanismMotor`](mechanism-sim.md) objects. YAPS steps them 1000 times per second, and they drain the same battery.
* **`withStepListener(DoubleConsumer)`**: Runs your code after every 1 ms step, with the simulated time in seconds.

## Sensors and randomness

* **`withImu(BodyFrameImuPreset)`**: `PIGEON_TWO` (default), `NAVX_MXP` or `SYSTEMCORE_IMU`.
* **`withCanBus(CanBusProfile)`**: Timing of the bus that `SimWorld.getCanBus()` returns. It does not delay your motors or sensors. Default `CAN_CLASSIC`.
* **`withGamePieceVariation(GamePieceVariationSpec)`**: Makes each game piece a little different. Default: all are the same.
* **`withSeed(long)`**: Start value for all random numbers. The same seed gives the same simulation. Default `2026`.

## Getters

Each `withX(...)` has a `getX()`, for example `getMass()`. `getRobotModel()` returns an `Optional`, and `getDriveAdapters()` and `getMechanisms()` a list.

## Example

```java
RobotSimConfig robotConfig =
    new RobotSimConfig()
        .withMass(Pounds.of(125))
        .withTrackWidth(Inches.of(22.75))
        .withWheel(SwerveWheelPreset.NEOPRENE_TREAD)
        .withDriveMotor(DCMotor.getKrakenX60Foc(1))
        .withGearing(6.75)
        .withStatorCurrentLimit(Amps.of(60))
        .withSupplyCurrentLimit(Amps.of(40));
```
