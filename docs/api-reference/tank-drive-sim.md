---
description: Drives the simulated robot from the left and right motor voltages of your tank drive code.
icon: arrows-left-right
---

# TankDriveSim

Reads the voltages of your left and right motors, steps the world, and sends the motion back to your encoders.

**Package:** `yaps.wpilib`

The robot needs a [`TankRobotSimConfig`](tank-robot-sim-config.md).

## Constructor

* **`new TankDriveSim(SimWorld, left, right)`**: Connects two [`MotorSimAdapter`](motor-sim-adapter.md) objects to robot `0`. If a side has several motors, pass the leader.

If the same adapters are in `TankRobotSimConfig.withDriveAdapters(...)`, the order must match. Otherwise, the constructor throws an `IllegalArgumentException`.

## Methods

* **`withBatteryVoltageConsumer(Consumer<Voltage>)`**: Receives the battery voltage after every step.
* **`simIterate()`**: Reads the voltages, advances the world by 20 ms, and updates the motors. It calls `world.simIterate()` itself, so do not call that too.

Positive voltage drives forward on both sides. Rotor positions are before the gearbox, and the current is that of one motor.

## Example

```java
TankDriveSim tankSim = new TankDriveSim(world, left, right);

// Every 20 ms:
tankSim.simIterate();
world.updateTelemetry();
```
