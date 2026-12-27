---
description: Moves the elevator, arm or flywheel of a custom robot with the voltage of your motors.
icon: elevator
---

# MechanismSim and MechanismMotor

Run your own mechanism code in the simulation. The closed loop of your motor controller moves the joint, and gravity pushes back.

**Package:** `yaps.wpilib`

**Needs:** a [`RobotModel`](robot-model.md) with a `<motor>` actuator on each joint. Leave its `gear` at 1.

## MechanismMotor

* **`MechanismMotor.hinge(String actuator, String joint, DCMotor, double reduction)`**: An arm, turret, roller or flywheel.
* **`MechanismMotor.slide(String actuator, String joint, DCMotor, double reduction, Distance drumRadius)`**: An elevator.
* **`withAdapter(HardwareSimulationAdapter)`**: Connects a simulated motor controller, usually a [`MotorSimAdapter`](motor-sim-adapter.md).
* **`setVoltage(double)`** and **`getState()`**: Without an adapter, from any thread.

The two names are those in your MJCF file. The inertia of the spinning rotor goes into the `armature` of the joint.

## MechanismSim

* **`new MechanismSim(MechanismMotor...)`**
* **`configure(RobotSimConfig)`**: Call it before you create the world.
* **`configure(RobotSimConfig, frontLeft, frontRight, backLeft, backRight)`**: The same with drive motors. Replaces `withDriveAdapters(...)`.
* **`attach(SimWorld)`**: Connects the motors. After that, `world.simIterate()` also runs the mechanisms.
* **`startRealTime(Supplier<SimWorld>, Consumer<SimWorld>)`**: Instead of `attach`. Runs the world in its own thread and spreads the 1 ms steps evenly over time. Use it with Phoenix 6, whose simulated firmware runs in real time.

{% hint style="info" %}
With [`SwerveDriveSim`](swerve-drive-sim.md), build it from `world.getRobot(0).getDriveAdapters()`.
{% endhint %}

## Example

```java
MechanismMotor elevator =
    MechanismMotor.slide(
            "elevator_motor", "elevator_joint", DCMotor.getKrakenX60Foc(2), 10.0, Inches.of(0.9))
        .withAdapter(elevatorAdapter);

MechanismSim mechanisms = new MechanismSim(elevator);
SimWorld world = new SimWorld(new SimWorldConfig(mechanisms.configure(robotConfig)));
mechanisms.attach(world);
```

## Limits

* Mechanisms do not drain the battery.
* A motor with 0 V brakes. Coast mode is not simulated.
