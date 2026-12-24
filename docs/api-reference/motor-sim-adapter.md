---
description: Connects one simulated motor controller, such as a TalonFX or a SPARK, to YAPS.
icon: plug
---

# MotorSimAdapter

Tells YAPS the voltage of one motor, and tells the motor how it turned.

**Package:** `yaps.wpilib`

**Implements:** `yaps.spi.HardwareSimulationAdapter`

**Used by:** [`SwerveDriveSim`](swerve-drive-sim.md) and [`RobotSimConfig.withDriveAdapters(...)`](robot-sim-config.md#motors-and-battery)

## Create it

* **`MotorSimAdapter.withUnits(String name, Supplier<Voltage>, RotorFeedbackWithUnits)`**: The callback gets WPILib units: `Angle`, `AngularVelocity`, `Voltage`, `Current` and `Time`.
* **`new MotorSimAdapter(String name, DoubleSupplier, RotorFeedback)`**: The same with plain numbers, in rad, rad/s, V, A and s.

## What the callback gets

1. **Position** of the rotor. It counts up without limit.
2. **Velocity** of the rotor.
3. **Voltage** of the battery.
4. **Stator current**, the current inside the motor.
5. **Time** since the start of the simulation.

Position and velocity are those of the motor, before the gearbox.

## Example

{% tabs %}
{% tab title="Phoenix 6" %}
```java
TalonFXSimState motor = talon.getSimState();

MotorSimAdapter adapter =
    MotorSimAdapter.withUnits(
        "front left",
        motor::getMotorVoltageMeasure,
        (position, velocity, battery, statorCurrent, time) -> {
          motor.setSupplyVoltage(battery);
          motor.setRawRotorPosition(position);
          motor.setRotorVelocity(velocity);
        });
```
{% endtab %}

{% tab title="REVLib" %}
{% hint style="info" %}
**REVLib `2027.0.0-beta-1` or newer:** Use [`SparkSimHooks`](spark-sim-hooks.md) instead. There, this form of `iterate(...)` is deprecated and ignores the battery voltage.
{% endhint %}

```java
SparkFlexSim motor = new SparkFlexSim(spark, DCMotor.getNeoVortex(1));

MotorSimAdapter adapter =
    MotorSimAdapter.withUnits(
        "front left",
        () -> Volts.of(motor.getAppliedOutput() * motor.getBusVoltage()),
        (position, velocity, battery, statorCurrent, time) ->
            motor.iterate(velocity.in(RPM), battery.in(Volts), 0.02));
```
{% endtab %}
{% endtabs %}
