# YAPS examples

- **[`swerve-sim`](swerve-sim/src/main/java/first/robot/Robot.java)**: A swerve robot that drives laps around the blue Hub of the 2026 field. It climbs two Bumps and shoots one FUEL per lap.
- **[`custom-season-field`](custom-season-field/arena-spec.json)**: The measurements of a field as JSON. [How do I add a new season field?](../docs/documentation/how-to/kickoff-field-pack.md) uses it.

CI compiles and tests `swerve-sim` on every pull request, so the code always fits the current YAPS.

## Run swerve-sim

You need Java 25, [AdvantageScope](https://docs.advantagescope.org), and a copy of this repository. No robot project and no motor library are needed.

1. **Build the physics library.** Follow the first two steps of [Build YAPS from source](../docs/documentation/contributing/build-from-source.md). You can skip this for a first look, but then the robot drives through everything and does not score.
2. **Start the robot.** From the root of the repository:

   ```sh
   ./gradlew :swerve-sim:run
   ```

   On Windows, type `gradlew` instead of `./gradlew`. The console prints `Connect AdvantageScope to localhost`.
3. **Connect AdvantageScope.** Choose **File**, **Connect to Simulator**.
4. **Show the robot.** Open a **3D Field** tab and select the 2026 field. In the list on the left, open `YAPS`. Drag `RobotPoseCenterRed` onto the field and choose **Robot**. Then drag `GamePiecesCenterRed` there and choose **Game Piece**. In the settings of AdvantageScope, set **Coordinate System** to **Center/Red**.

**Check it:** The robot tilts when it climbs a Bump. At the end of each lap, it shoots a ball into the blue Hub.

After about 7 minutes, the battery is nearly empty and the robot browns out. Restart it to get a full one.

### Let the robot code run the motors

By default, the robot asks YAPS for a speed. This command sends four motor voltages instead, as your own swerve code does:

```sh
./gradlew :swerve-sim:run --args=voltage
```

This mode accelerates harder, so the battery is empty sooner.

### If it did not work

- **`YAPS runs WITHOUT MuJoCo`**: The physics library is not in `yaps-native/build`. If it is somewhere else, add `-Dyaps.native.library=<path to the library>`.
- **AdvantageScope does not connect**: Another robot program is still running. Close it, and start the example again.
- **The robot is in the wrong place on the field**: Set **Coordinate System** to **Center/Red** in the settings of AdvantageScope.

## Read the code

- **[`Robot.java`](swerve-sim/src/main/java/first/robot/Robot.java)**: The robot. Look for the comments `1. Describe your robot`, `2. Put it on a field` and `3. Step it from the robot loop`.
- **[`DriveModule.java`](swerve-sim/src/main/java/first/robot/DriveModule.java)**: One swerve module with its own speed controller. A `MotorSimAdapter` connects it to YAPS.
- **[`Main.java`](swerve-sim/src/main/java/first/Main.java)**: Starts NetworkTables and calls the robot every 20 ms.
- **[`RobotTest.java`](swerve-sim/src/test/java/first/robot/RobotTest.java)**: Drives one lap in both modes, with and without MuJoCo.

## Use it in your robot project

The example runs without the WPILib robot program, so `Main` does the job of `TimedRobot`. To use `Robot` in a real project:

1. Copy `Robot.java` and `DriveModule.java` into `src/main/java/first/robot/`.
2. Change the class to `public final class Robot extends TimedRobot implements AutoCloseable`, and import `org.wpilib.framework.TimedRobot`.
3. Keep the `Main.java` of your project.
4. Start the simulation and enable **Autonomous**.

The methods already have the names that WPILib calls. To start your own drivetrain with commands, read [Drive a simulated swerve robot](../docs/documentation/tutorials/wpilib-swerve-and-runtime.md).
