---
description: Loads your own robot from an MJCF file, with moving mechanisms.
icon: cube
---

# RobotModel

Your own robot in MJCF, the XML format of MuJoCo. [How do I load a custom CAD robot (MJCF)?](../documentation/how-to/load-a-custom-cad-robot.md) shows a complete file.

**Package:** `yaps.core.scene`

**Used by:** [`RobotSimConfig.withRobotModel(...)`](robot-sim-config.md)

## Create it

* **`RobotModel.fromMjcf(Path mjcfFile, String rootBodyName)`**: Reads a file. Mesh paths start from its folder.
* **`RobotModel.fromMjcfString(String mjcfXml, Path assetDirectory, String rootBodyName)`**: The same from text. `assetDirectory` may be `null` if there are no meshes.

## From the mechanism builder

`ArticulatedMechanismMjcfBuilder` writes the MJCF for a box chassis with an elevator, a turret or an arm. Call `buildRobotModel()` to use it in a world:

```java
RobotModel model =
    ArticulatedMechanismMjcfBuilder.create()
        .withChassis(52.0, 0.60, 0.0508)
        .withTurret(2.8, -2.0, 2.5, 0.025)
        .buildRobotModel();
```

The origin of the chassis is `0.25 m` above the carpet, and the model already has that height. Wheels from `withEllipticSwerveModules(...)` touch nothing, because YAPS adds its own. Give `RobotSimConfig` the same track width and wheel radius as `withChassis(...)`.

### Motor names

The builder names the motors and joints. Pass these names to [`SimRobot`](sim-robot.md):

| Added with | Motor for `setMotorCommand(...)` | Command | Range | Joints for `getJointPosition(...)` |
| --- | --- | --- | --- | --- |
| `withTendonElevator(...)` | `elevator_motor` | Force in newtons. Positive raises the elevator. | -150 to 150 | `elevator_stage1_slide`, `elevator_carriage_slide` |
| `withTurret(...)` | `turret_motor` | Torque in newton meters. Positive turns it counterclockwise. | -20 to 20 | `turret_yaw` |
| `withPivotingArm(...)` | `arm_motor` | Torque in newton meters. Positive lowers the arm, and negative raises it. | -60 to 60 | `arm_pitch` |

A command outside of the range is limited to it.

{% hint style="warning" %}
These commands are forces and torques, not target positions. `setMotorCommand("elevator_motor", 0.8)` pushes with 0.8 N, which does not lift the elevator. In the [custom robot guide](../documentation/how-to/load-a-custom-cad-robot.md#move-the-mechanism), the same line sets a target height of 0.8 m, because the file there uses a `<position>` actuator.
{% endhint %}

Nothing holds a target position for you here. Compute the force or torque in your own code in every period.

## Options

* **`withOriginHeightMeters(double)`**: Height of the origin of the root body above the carpet. Default `0.0`, as in AdvantageScope models.
* **`withComponentBodies(String...)`**: The bodies to publish as moving parts, in the order of the `components` in AdvantageScope's `config.json`. Default: every body below the root body, in the order of the file.

## What the file needs

* The root body has a `<freejoint/>`.
* CAD wheels have `contype="0" conaffinity="0"`. YAPS adds four wheels of its own, at the corners of a square with the side `withTrackWidth(...)`.
* Everything is in one file. `<include>` is not supported.

YAPS ignores the floor, the lights and the solver options in the file.

## Limits

* The world needs MuJoCo and can have no other robots. All fields work, also with game pieces and obstacles.
* The robot cannot start inside a part of the field. The exception names the part. See [`setSimPose(...)`](sim-world.md#drive-your-robot).
* MuJoCo runs at 1000 Hz, also with game pieces. The built-in chassis uses 500 Hz then, so a custom robot among many game pieces takes more computing time.
* Mass and center of mass come from the file. `withMass(...)` and `withCenterOfMassHeight(...)` have no effect.
* The grip of each wheel uses the height of the center of mass at the start. Raising an elevator changes how the robot tips, but not how the load moves between the wheels.
* Mechanism motors draw current from the battery only if you add them with [`withMechanisms(...)`](robot-sim-config.md#motors-and-battery).

## Example

```java
RobotModel model =
    RobotModel.fromMjcf(Path.of("robot.xml"), "robot").withComponentBodies("elevator");
RobotSimConfig robotConfig = new RobotSimConfig().withRobotModel(model);
```
