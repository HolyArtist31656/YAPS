---
description: >-
  Replace the built-in box robot with your own MJCF file, move its mechanisms,
  and animate it in AdvantageScope.
icon: cube
---

# How do I load a custom CAD robot (MJCF)?

By default, your simulated robot is a box on four wheels. With [`RobotModel`](../../api-reference/robot-model.md), you load your own shape, and an elevator or arm that you can move.

**MJCF** is the XML format of MuJoCo for robots. Some tools export it from CAD, such as [onshape-to-robot](https://onshape-to-robot.readthedocs.io) for Onshape. You can also write it by hand, as below.

{% stepper %}
{% step %}
### Prepare the MJCF file

Save this as `src/main/deploy/robot.xml`. It is a chassis with an elevator that moves up to `1 m`:

```xml
<mujoco>
  <worldbody>
    <body name="robot">
      <freejoint/>
      <geom type="box" size="0.38 0.38 0.05" pos="0 0 0.12" mass="45"/>
      <body name="elevator" pos="0.1 0 0.2">
        <joint name="elevator_joint" type="slide" axis="0 0 1" range="0 1" damping="200"/>
        <geom type="box" size="0.05 0.2 0.05" mass="5" contype="0" conaffinity="0"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="elevator_motor" joint="elevator_joint" kp="2000"/>
  </actuator>
</mujoco>
```

Four rules for your own file:

* The outer `<body>` needs a `<freejoint/>`, so that the robot can move.
* Its origin is on the floor, in the middle between the wheels. X points forward. For another height, call `withOriginHeightMeters(...)`.
* Give the CAD wheels `contype="0" conaffinity="0"`. YAPS adds its own wheels, and yours would drag on the carpet.
* Put everything into one file. `<include>` is not supported.

**Check it:** The file opens in MuJoCo's own [viewer](https://mujoco.readthedocs.io/en/stable/programming/samples.html#simulate).

**If it does not work:** The viewer names the line with the mistake. A mesh that is not found needs a path relative to the XML file.
{% endstep %}

{% step %}
### Load it

```java
RobotModel model =
    RobotModel.fromMjcf(
            Filesystem.getDeployDirectory().toPath().resolve("robot.xml"), "robot")
        .withComponentBodies("elevator");

RobotSimConfig robotConfig =
    new RobotSimConfig().withTrackWidth(Meters.of(0.60)).withRobotModel(model);

SimWorld world =
    new SimWorld(
        new SimWorldConfig(robotConfig)
            .withNativeRequired(true)
            .withTelemetry("YAPS", TelemetryVerbosity.MID));
```

`"robot"` is the name of the outer body. The mass now comes from the MJCF file, so `withMass(...)` has no effect.

**Check it:** `world.getRobot(0).getComponentBodyNames()` returns `[elevator]`.

**If it does not work:**

* **An exception about robots**: A custom robot needs a world with one robot. Season fields such as `withSeasonField("rebuilt")` and game pieces work.
* **An exception that the robot is inside something**: The CAD overlaps a wall, an obstacle or a ramp where the robot starts. Before the first `simIterate()`, move it to a free place with `world.setSimPose(...)`.
* **An exception about MuJoCo**: Custom robots do not run headless. See [Troubleshooting](../tutorials/troubleshooting.md#the-robot-drives-through-everything).
{% endstep %}

{% step %}
### Move the mechanism

Send a command to an actuator, and read a joint:

```java
SimRobot robot = world.getRobot(0);

robot.setMotorCommand("elevator_motor", 0.8);
double height = robot.getJointPosition("elevator_joint");
```

The actuator type decides what the number means. For `<position>`, it is a target in meters or radians. For `<motor>`, it is a force or torque. The command holds until you send another one.

Robots from `ArticulatedMechanismMjcfBuilder.buildRobotModel()` use `<motor>`. There, `0.8` is a force of 0.8 N and not a height. See their [motor names and units](../../api-reference/robot-model.md#motor-names).

These commands do not draw current from the simulated battery. To run the mechanism with the voltage of your motor controllers, and to drain the battery with it, use [`MechanismMotor`](../../api-reference/mechanism-sim.md).

**Check it:** After two seconds, `getJointPosition("elevator_joint")` is about `0.78`. The weight pulls it a little below the target.

**If it does not work:** If it stops much lower, the actuator is too weak for the weight. Raise `kp`.
{% endstep %}

{% step %}
### Animate it in AdvantageScope

YAPS publishes `YAPS/RobotComponentPoses`, one pose per name in `withComponentBodies(...)`. AdvantageScope moves the parts of your own robot model with them.

1. Export the chassis as `model.glb` and each moving part as `model_0.glb`, `model_1.glb` and so on.
2. List the parts in `config.json`, in the same order as in `withComponentBodies(...)`. AdvantageScope's guide to [custom assets](https://docs.advantagescope.org/more-features/custom-assets) describes the file.
3. Drag `RobotComponentPoses` onto the robot in the 3D Field tab and choose **Component**.

**Check it:** The elevator of the model rises with the simulation.

**If it does not work:**

* **The parts move, but in the wrong place**: `zeroedPosition` and `zeroedRotations` have to move each part so that the origin of its MJCF body is at the origin of the robot.
* **The wrong part moves**: The order in `config.json` and in `withComponentBodies(...)` differs.
{% endstep %}
{% endstepper %}
