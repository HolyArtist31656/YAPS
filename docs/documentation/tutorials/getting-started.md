---
description: >-
  Install YAPS in an empty WPILib 2027 project and watch a simulated robot drive
  in AdvantageScope.
icon: flag-checkered
---

# Add YAPS to a robot project

At the end of this tutorial, a robot drives across the 2026 field on your screen. You need no robot, no controller and no motor code.

You write two short files. The second one describes your robot and moves it. YAPS then works out what the motors, tires and battery would do.

## Before you start

* Install [WPILib 2027](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/wpilib-setup.html). It comes with Java 25, VS Code and AdvantageScope, the program that shows the robot in 3D.
* Know how to open a project and edit a Java file. The rest is explained here.

{% hint style="warning" %}
YAPS is a pre-release. The only version is `0.1.0-SNAPSHOT`, and it can change overnight. Use it at home, not at an event.
{% endhint %}

{% stepper %}
{% step %}
### Create an empty project

In VS Code, press `Ctrl+Shift+P` and run **WPILib: Create a new project**. Choose **Template**, **Java**, **Timed Robot**, and enter your team number.

**Check it:** The project has the files `src/main/java/first/Main.java` and `src/main/java/first/robot/Robot.java`.

**If it does not work:** If the folder is called `frc` and not `first`, you have an older WPILib. Install WPILib 2027 and create the project again.
{% endstep %}

{% step %}
### Install the vendordep

A vendordep is a small file that tells your project where to download a library.

Run **WPILib: Manage Vendor Libraries**, choose **Install new libraries (online)**, and paste this address:

```text
https://holyartist31656.github.io/YAPS/vendordeps/YAPS.json
```

This also downloads MuJoCo, the physics engine inside YAPS, for Windows, macOS and Linux.

**Check it:** The file `vendordeps/YAPS.json` exists, and **WPILib: Build Robot Code** prints `BUILD SUCCESSFUL`.

**If it does not work:**

* **`Could not resolve yaps`**: The computer is offline, or the network blocks the address. Build once at home. After that, it also works offline.
* **The library is not in the list of installed libraries**: Paste the address again, without spaces around it.
{% endstep %}

{% step %}
### Allow Java to load MuJoCo

MuJoCo is not written in Java, so Java asks for permission to load it. Add this at the end of `build.gradle`:

```groovy
tasks.withType(JavaExec).configureEach {
  jvmArgs '--enable-native-access=ALL-UNNAMED'
}
```

**Check it:** The project still builds.

**If it does not work:** An error in `build.gradle` names a line. Check that you copied both braces.
{% endstep %}

{% step %}
### Write the robot

Replace the content of both files. Copy them as they are. The numbers for your own robot come in a later tutorial.

{% tabs %}
{% tab title="Robot.java" %}
```java
package first.robot;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.framework.TimedRobot;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;

public class Robot extends TimedRobot {
  private SimWorld world;

  /** WPILib calls this once, and only in simulation. */
  @Override
  public void simulationStart() {
    RobotSimConfig robotConfig =
        new RobotSimConfig()
            .withMass(Kilograms.of(56))
            .withTrackWidth(Meters.of(0.60))
            .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE);

    world =
        new SimWorld(
            new SimWorldConfig(robotConfig)
                .withSeasonField("rebuilt")
                .withTelemetry("YAPS", TelemetryVerbosity.MID));
  }

  /** WPILib calls this every 20 ms, and only in simulation. */
  @Override
  public void simulationPeriodic() {
    // Two seconds to one side, two seconds to the other.
    double seconds = world.getSimulationTime().in(Seconds);
    double speed = seconds % 4.0 < 2.0 ? 1.5 : -1.5;

    world.setFieldRelativeChassisSpeeds(new ChassisVelocities(0.0, speed, 0.0));
    world.simIterate();
    world.updateTelemetry();
  }
}
```
{% endtab %}

{% tab title="Main.java" %}
```java
package first;

import first.robot.Robot;
import org.wpilib.framework.RobotBase;

public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
```
{% endtab %}
{% endtabs %}

**Check it:** The project builds.

**If it does not work:**

* **`package yaps.core.config does not exist`**: The vendordep is missing. Repeat [Install the vendordep](#install-the-vendordep).
* **`cannot find symbol: class TimedRobot`**: Check the import. In 2027 it is `org.wpilib.framework.TimedRobot`.
{% endstep %}

{% step %}
### Watch it drive

Run **WPILib: Simulate Robot Code** and select the simulation GUI. Then open AdvantageScope:

1. Choose **File**, **Connect to Simulator**.
2. Open a **3D Field** tab with **+**, and select the 2026 field at the bottom.
3. In the list on the left, open `YAPS`. Drag `RobotPoseCenterRed` onto the field and choose **Robot**.
4. Open the settings of AdvantageScope and set **Coordinate System** to **Center/Red**. This is the origin of WPILib 2027.

**Check it:** The robot slides from side to side in front of the blue wall. It moves while it is disabled, because this test code does not ask whether it is enabled.

**If it does not work:**

* **There is no `YAPS` in the list**: Check that `updateTelemetry()` runs, and that AdvantageScope says it is connected.
* **The robot is on the wrong half of the field**: Open the settings of AdvantageScope and check that **Coordinate System** is **Center/Red**.
{% endstep %}

{% step %}
### Break it on purpose

Now test the physics. Replace the line with `setFieldRelativeChassisSpeeds` and start the simulation again:

```java
world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-3.0, 0.0, 0.0));
```

This asks for 3 m/s toward the red wall, forever. X points to the blue wall, so the value is negative. The blue Hub stands in the way.

**Check it:** The robot hits the Hub and stops. Plot `BatteryVoltageVolts` in a **Line Graph** tab: it drops below 12 V and keeps falling, because the motors keep pushing. A real robot has the same problem in a pushing match.

**If it does not work:** If the robot drives through the Hub, YAPS runs without MuJoCo. Look for `YAPS runs WITHOUT MuJoCo` in the console, and see [Troubleshooting](troubleshooting.md#the-robot-drives-through-everything).
{% endstep %}
{% endstepper %}

You now have a robot with mass, grip and a battery. [How YAPS simulates a robot](how-yaps-simulates-a-robot.md) explains the three parts of the code you copied.
