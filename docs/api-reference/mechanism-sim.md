---
description: Moves the elevator, arm or flywheel of a custom robot with the voltage of your motors.
icon: elevator
---

# MechanismSim and MechanismMotor

Run your own mechanism code in the simulation. The closed loop of your motor controller moves the joint, gravity pushes back, and the current comes from the same battery as that of the drive motors.

**Package:** `yaps.wpilib`

**Needs:** a [`RobotModel`](robot-model.md) with a `<motor>` actuator on each joint. Leave its `gear` at 1. Another actuator type or gear throws an `IllegalArgumentException` when you create the world.

## MechanismMotor

* **`MechanismMotor.hinge(String actuator, String joint, IntFunction<DCMotor>, int motorCount, double reduction)`**: An arm, turret, roller or flywheel.
* **`MechanismMotor.slide(String actuator, String joint, IntFunction<DCMotor>, int motorCount, double reduction, Distance drumRadius)`**: An elevator.
* **`withStatorCurrentLimit(Current)`**: Limit of the current inside each motor. Use the one from your motor controller config. Default `120 A`, as on a TalonFX.
* **`withAdapter(HardwareSimulationAdapter)`**: Connects a simulated motor controller, usually a [`MotorSimAdapter`](motor-sim-adapter.md).
* **`setVoltage(double)`** and **`getState()`**: Without an adapter, from any thread.

Pass every motor to [`RobotSimConfig.withMechanisms(...)`](robot-sim-config.md#motors-and-battery). The two names are those in your MJCF file. The inertia of the spinning rotor goes into the `armature` of the joint.

## MechanismSim

* **`MechanismSim.startRealTime(SimWorldConfig, Consumer<SimWorld>)`**: Creates the world, runs it in its own thread and spreads the 1 ms steps evenly over time. Use it with Phoenix 6, whose simulated firmware runs in real time. Interrupt the thread to stop it.

{% hint style="info" %}
**SPARKs in a plain `main()`:** Call `HAL.simPeriodicBefore()` and `HAL.simPeriodicAfter()` in every loop. Otherwise, the SPARKs stay at 0 V. A `TimedRobot` does this for you.
{% endhint %}

## Example

```java
MechanismMotor elevator =
    MechanismMotor.slide(
            "elevator_motor", "elevator_joint", DCMotor::getKrakenX60Foc, 2, 10.0, Inches.of(0.9))
        .withStatorCurrentLimit(Amps.of(80))
        .withAdapter(elevatorAdapter);

SimWorld world = new SimWorld(new SimWorldConfig(robotConfig.withMechanisms(elevator)));
```

## Limits

* Only the stator current is limited. Supply current limits are not simulated here.
* The motors do not heat up.
* A motor with 0 V brakes. Coast mode is not simulated.
