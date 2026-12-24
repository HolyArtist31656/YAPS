---
description: >-
  The three layers of every YAPS simulation, and what happens in one 20 ms tick.
icon: layer-group
---

# How YAPS simulates a robot

Every YAPS program has the same three layers. Once you know them, you can read any example in these docs.

<figure><img src="../.gitbook/assets/yaps-three-layers.svg" alt="Three boxes from top to bottom. One, RobotSimConfig: your robot, with mass, wheels, motors and battery. Two, SimWorld: the field, contact, traction and game pieces. Three, the robot loop: simIterate and updateTelemetry every 20 ms."><figcaption><p>Describe the robot, put it on a field, and step it from your loop.</p></figcaption></figure>

You need the project from [Add YAPS to a robot project](getting-started.md).

{% stepper %}
{% step %}
### Describe the robot

[`RobotSimConfig`](../../api-reference/robot-sim-config.md) holds the facts about your robot. Start with `new RobotSimConfig()` and add what you know:

```java
RobotSimConfig robotConfig =
    new RobotSimConfig()
        .withMass(Kilograms.of(56))
        .withTrackWidth(Meters.of(0.60))
        .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
        .withDriveMotor(DCMotor.getKrakenX60Foc(1))
        .withGearing(6.75)
        .withStatorCurrentLimit(Amps.of(60))
        .withSupplyCurrentLimit(Amps.of(40));
```

Everything has a default, so you can leave lines out. Two words need an explanation:

* **Stator current**: The current inside the motor. It sets how hard the motor pushes.
* **Supply current**: The current that the motor takes from the battery. It sets how far the battery voltage falls.

**Check it:** The code builds. `robotConfig.getGearing()` returns `6.75`.

**If it does not work:** A value that makes no sense throws a `RobotSimConfigurationException`. Its message names the method to fix.
{% endstep %}

{% step %}
### Put it in a world

[`SimWorldConfig`](../../api-reference/sim-world-config.md) describes what is around the robot, and [`SimWorld`](../../api-reference/sim-world.md) creates it:

```java
SimWorld world =
    new SimWorld(
        new SimWorldConfig(robotConfig)
            .withSeasonField("rebuilt")
            .withGamePieceCount(24)
            .withTelemetry("YAPS", TelemetryVerbosity.MID));
```

Without `withSeasonField(...)`, you get open carpet with four walls. `"rebuilt"` is the 2026 field.

Create the world in `simulationStart()`. WPILib calls that method only on your computer. YAPS does not run on the SystemCore, the computer on a real robot.

**Check it:** `world.isNativePhysicsActive()` returns `true`. This means that MuJoCo runs, the engine that lets things collide.

**If it does not work:** If it returns `false`, the console says why. See [Troubleshooting](troubleshooting.md#the-robot-drives-through-everything).
{% endstep %}

{% step %}
### Step it from the robot loop

A robot program repeats the same work every 20 ms. Your simulation does too:

```java
world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-1.0, 0.0, 0.0));
world.simIterate();
world.updateTelemetry();
```

<figure><img src="../.gitbook/assets/yaps-20ms-loop.svg" alt="A loop with three boxes. One, robot code sends chassis speeds or motor voltages. Two, simIterate runs motors, battery and tires at 1000 Hz and MuJoCo contact at 1000 Hz, or 500 Hz with game pieces and the built-in chassis. Three, results: poses, encoders and updateTelemetry. An arrow leads back to robot code for the next tick."><figcaption><p>One tick. YAPS divides your 20 ms into many small physics steps.</p></figcaption></figure>

* **`setFieldRelativeChassisSpeeds(...)`**: Asks for a speed. X points to the blue wall, as in WPILib 2027, so `-1.0` drives away from it. The robot only gets as fast as its motors, tires and battery allow.
* **`simIterate()`**: Moves the world forward by 20 ms. Call it once per loop.
* **`updateTelemetry()`**: Sends the result to AdvantageScope.

**Check it:** After one second, `world.getSimPose().getX()` has dropped by a little less than `1.0`. The robot needs time to speed up, as a real one does.

**If it does not work:**

* **The robot runs too fast**: `simIterate()` runs twice per loop. Call it from one place only.
* **The robot stands still**: Send speeds before `simIterate()`, and check that they are not zero.
{% endstep %}

{% step %}
### Read the results

The world knows things that a real robot can only estimate:

```java
Pose2d truePose = world.getSimPose();
Voltage battery = world.getBatteryVoltage();
boolean brownedOut = world.isBrownedOut();
```

The pose is the exact position on the field. Compare your odometry with it to see how far your code is off. A **brownout** is a battery voltage so low that the robot switches its motors off.

**Check it:** Drive fast and brake hard. `getBatteryVoltage()` falls while the robot speeds up.

**If it does not work:** If the voltage stays above 12 V, the robot is not working hard. Ask for more speed, or push against a wall.
{% endstep %}
{% endstepper %}

## Two ways to drive

* **Chassis speeds**: You ask for a robot speed, as above. YAPS runs the motors for you. Use this to test paths, driving and game strategy.
* **Motor voltages**: Your own swerve code runs, with its encoders and feedback control. Use this to test that code before the robot is built.

[Drive a simulated swerve robot](wpilib-swerve-and-runtime.md) shows both.
