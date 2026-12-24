<h1 align="center">YAPS</h1>

<p align="center"><b>Yet Another Physics Simulator</b><br>
Drive your robot on a simulated field before it is built.</p>

<p align="center">
  <a href="https://github.com/HolyArtist31656/YAPS/actions/workflows/continuous-integration.yml"><img src="https://github.com/HolyArtist31656/YAPS/actions/workflows/continuous-integration.yml/badge.svg" alt="CI status"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-LGPL--3.0--or--later-blue" alt="License: LGPL-3.0-or-later"></a>
</p>

<p align="center">
  <a href="docs/documentation/README.md"><b>Documentation</b></a> |
  <a href="examples/README.md"><b>Examples</b></a> |
  <a href="MIGRATION.md">Migration Guide</a> |
  <a href="docs/changelog/README.md">Changelog</a>
</p>

---

YAPS is an open-source physics simulator for FRC robots. It runs on your computer, next to your WPILib 2027 robot code in Java, and shows the robot in AdvantageScope.

<p align="center">
  <img src="docs/.gitbook/assets/yaps-three-layers.svg" width="800" alt="Three boxes from top to bottom. One, RobotSimConfig: your robot, with mass, wheels, motors and battery. Two, SimWorld: the field, contact, traction and game pieces. Three, the robot loop: simIterate and updateTelemetry every 20 ms.">
</p>

## Why YAPS?

- **Real contact.** Robots, walls, ramps and balls push each other. The physics engine is [MuJoCo](https://mujoco.org).
- **Real traction.** Every wheel slips when it asks for more grip than its tread has. Tall robots tip.
- **Real batteries.** The voltage falls when you drive hard, and the robot browns out if you overdo it.
- **Real game pieces.** Shoot up to 504 balls with drag and spin, and count the ones that land in the Hub.
- **Repeatable tests.** The same code gives the same result on every run, so you can test it in CI.

## Get started

1. **Create a WPILib 2027 project** in Java.
2. **Install the YAPS vendordep.** In VS Code, run **WPILib: Manage Vendor Libraries**, choose **Install new libraries (online)**, and paste:

   ```text
   https://holyartist31656.github.io/YAPS/vendordeps/YAPS.json
   ```

3. **Allow Java to load the physics engine.** Add this to the end of `build.gradle`:

   ```groovy
   tasks.withType(JavaExec).configureEach {
     jvmArgs '--enable-native-access=ALL-UNNAMED'
   }
   ```

4. **Follow the first tutorial.** [Add YAPS to a robot project](docs/documentation/tutorials/getting-started.md) takes you from an empty project to a robot that drives in AdvantageScope.

> **Pre-release:** The only version is `0.1.0-SNAPSHOT`. It can change on any day. Do not use a SNAPSHOT at an event.

## What it looks like

A swerve robot on the 2026 field:

```java
public class Robot extends TimedRobot {
  private SimWorld world;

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

  @Override
  public void simulationPeriodic() {
    world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-1.0, -0.5, 0.0));
    world.simIterate(); // 20 ms of motors, tires, battery and contact
    world.updateTelemetry(); // shows the robot in AdvantageScope
  }
}
```

[`examples/swerve-sim`](examples/README.md) is a complete robot that drives laps on this field and shoots.

## If it did not work

- **The robot drives through everything**: The console says `YAPS runs WITHOUT MuJoCo`. Start with **WPILib: Simulate Robot Code** or `./gradlew simulateJava`.
- **AdvantageScope shows no robot**: Choose **File**, **Connect to Simulator**, and drag `YAPS/RobotPoseCenterRed` onto a 3D Field tab.
- **The robot is in the wrong place**: Set **Coordinate System** to **Center/Red** in the settings of AdvantageScope.

More answers are in [Troubleshooting](docs/documentation/tutorials/troubleshooting.md).

## Contributing

Bug reports and pull requests are welcome. [Build YAPS from source](docs/documentation/contributing/build-from-source.md), then run `./gradlew check` before you open a pull request against `main`.

## License

YAPS is licensed under the [GNU Lesser General Public License v3.0 or later](LICENSE).
