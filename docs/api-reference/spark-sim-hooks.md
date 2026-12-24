---
description: Connects the simulated SPARKs of REVLib 2027.0.0-beta-1 or newer to YAPS.
icon: plug
---

# SparkSimHooks and SparkSimConfig

YAPS moves the motors and has the battery. REVLib runs the firmware of each SPARK.

**Package:** `yaps.wpilib`

**Needs:** REVLib `2027.0.0-beta-1` or newer. Without it, the constructor throws an `IllegalStateException`.

YAPS only touches REVLib if you create a `SparkSimHooks`. Create it once, only in simulation.

## SparkSimHooks

* **`new SparkSimHooks(SparkSimConfig)`**: Applies the settings to all SPARKs. It also stops REVLib from writing the battery voltage of the robot controller. `REVSim.reset()` undoes both.
* **`connect(String name, sparkSim)`**: Takes a `SparkMaxSim` or `SparkFlexSim` and returns a [`MotorSimAdapter`](motor-sim-adapter.md).
* **`addLoad(Supplier<Current>)`**: Adds a current, such as that of a compressor, to `REVSim.battery().getTotalCurrent()`. Close the returned handle to remove it. The voltage of the SPARKs and the battery of YAPS do not change.

Inverted motors and `encoder.setPosition(...)` need no extra code.

## SparkSimConfig

* **`withBusFidelity(BusFidelity)`**: `INSTANT` (default) delivers every CAN frame at once. `REALISTIC` lets frames wait for each other. REVLib on its own changes to realistic when the simulation GUI is open.
* **`withNoiseSeed(long)`**: Start value of REVLib's sensor noise. Default `2026`. REVLib turns the noise on when the simulation GUI is open.
* **`withTemperatureSim(boolean)`**: Lets the motors heat up in REVLib. Default `false`. It is separate from the motor temperature in YAPS.

With the defaults, tests give the same result on your computer and in CI.

## Delay

A new command reaches the wheels one robot loop later, because YAPS uses the voltage from the end of the loop before. If you also pass the adapters to `RobotSimConfig.withDriveAdapters(...)`, the delay is about `5 ms`.

## Example

```java
SparkSimHooks sparks = new SparkSimHooks(new SparkSimConfig());
MotorSimAdapter frontLeft =
    sparks.connect("front left", new SparkFlexSim(spark, DCMotor.getNeoVortex(1)));

// After creating all four and the SwerveDriveSim:
swerveSim.withBatteryVoltageConsumer(
    battery -> SystemcoreSim.setVInVoltage(battery.in(Volts)));
```

The last line gives `RobotController.getBatteryVoltage()` the voltage that the SPARKs see.
