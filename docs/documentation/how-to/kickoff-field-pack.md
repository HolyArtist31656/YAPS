---
description: >-
  Put the field of a new game into your simulation with one Java class, without
  changing YAPS.
icon: map
---

# How do I add a new season field?

Write a class that implements [`SeasonFieldProvider`](../../api-reference/season-field-provider.md) and register it. Robots and game pieces then collide with everything in it. This is called a **field pack**.

You can do this on the weekend of kickoff. Measure the field from the drawings, or from the official CAD.

{% stepper %}
{% step %}
### Measure the field

Write down the length and width, and a box for each solid part. A box needs its center, half its length, half its width, and its height.

Measure in meters from the corner at the right end of the blue alliance wall, seen from the drivers. X points to the red alliance, and Y points to the left. This is not the origin that WPILib 2027 and `getSimPose()` use. Field packs always measure from the corner, and YAPS converts.

Keep the places free where the robots start. They stand `2 m` from each alliance wall, in the middle of the field and `1.8 m` to the left and right of it.

**Check it:** The field is symmetric. The `x` of a blue part and the `x` of the same red part add up to the field length.

**If it does not work:** If they do not add up, you measured to an edge instead of the center.
{% endstep %}

{% step %}
### Write the provider

```java
package first.robot;

import java.util.List;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldManifest.FieldObstacle;
import yaps.spi.SeasonFieldProvider;

public final class KickoffField implements SeasonFieldProvider {
  @Override
  public String seasonIdentifier() {
    return "kickoff";
  }

  @Override
  public SeasonFieldManifest manifest() {
    return new SeasonFieldManifest(
        "kickoff",
        "Kickoff field",
        16.54, // length in meters
        8.21, // width in meters
        1.1, // carpet friction
        22, // AprilTags
        "measured-by-hand", // any text, see the last section
        List.of(
            FieldObstacle.standingOnCarpet("blue_post", 4.85, 4.105, 0.25, 0.25, 1.2),
            FieldObstacle.standingOnCarpet("red_post", 11.69, 4.105, 0.25, 0.25, 1.2)));
  }

  /** More field parts in MuJoCo's XML format (MJCF). Return "" if you need none. */
  @Override
  public String mjcfFieldFragment() {
    return """
        <geom name="low_bar" type="capsule" fromto="8.27 3 1 8.27 5 1" size="0.03"/>
        """;
  }
}
```

`mjcfFieldFragment()` is for shapes that are not upright boxes. MJCF is the XML format of MuJoCo. Write the elements without `<mujoco>` or `<worldbody>` around them. Angles are in degrees. Do not repeat the boxes from the manifest.

**Check it:** The project builds.

**If it does not work:** `standingOnCarpet(...)` takes the name, center x, center y, half the size along X, half the size along Y, and the full height.
{% endstep %}

{% step %}
### Register it and drive into it

Create the file `src/main/resources/META-INF/services/yaps.spi.SeasonFieldProvider` with one line:

```text
first.robot.KickoffField
```

Select the field by its name:

```java
SimWorld world =
    new SimWorld(new SimWorldConfig(new RobotSimConfig()).withSeasonField("kickoff"));
```

**Check it:** Drive toward a post. The robot stops when its bumper touches it.

**If it does not work:**

* **`there is no field pack 'kickoff'`**: The message lists the packs that were found. Check the name and content of the text file.
* **`Could not load season field 'kickoff'`**: MuJoCo rejected your MJCF. The end of the message names the problem.
* **The robot drives through the post**: The simulation runs without MuJoCo. Look for a warning in the console, and see [Troubleshooting](../tutorials/troubleshooting.md#the-robot-drives-through-everything).
{% endstep %}
{% endstepper %}

## Add a bar, a chain and a door

Robots have hung from something in most games since 2010. Bars, chains and doors all go into `mjcfFieldFragment()`. In the class above, replace that method with this one, and add the three methods of the next steps below it:

```java
  @Override
  public String mjcfFieldFragment() {
    return bar() + chain() + door();
  }
```

The numbers are measured from the corner, as above. To use the same numbers in your robot code, add `.withFieldOrigin(FieldOrigin.BLUE)` to the `SimWorldConfig`.

Add these imports as well:

```java
import java.util.Locale;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.field.FieldPartMjcf;
import yaps.core.scene.FieldMaterialPreset;
```

[`FieldPartMjcf`](../../api-reference/field-part-mjcf.md) writes the MJCF of the bar and the door for you.

{% stepper %}
{% step %}
### Bar

This is the Low Rung of the 2026 Tower: a pipe `42.2 mm` thick, `0.686 m` above the carpet.

```java
  private static String bar() {
    return FieldPartMjcf.bar(
        "bar",
        new Translation3d(6.5, 1.5, 0.686), // one end
        new Translation3d(6.5, 2.7, 0.686), // the other end
        0.0422, // thickness
        FieldMaterialPreset.STEEL);
  }
```

The two ends of the pipe have X, Y and height. For a post or a peg, turn the pipe.

**Check it:** A robot at `y = 2.1` drives under the bar. If you lower the bar to `0.2`, the robot stops at it.

**If it does not work:** If the lowered bar does not stop the robot either, look for a MuJoCo warning in the console. Without MuJoCo, nothing is solid.
{% endstep %}

{% step %}
### Chain

This chain has the size of those of the 2024 Stage. You need its two ends and the height of its lowest point. The method draws a curve through them, as 28 points.

```java
  private static String chain() {
    double x = 8.27;
    double rightEndY = 0.9;
    double leftEndY = 3.3;
    double endHeight = 1.22;
    double lowestHeight = 0.72;
    int points = 28;

    StringBuilder positions = new StringBuilder();
    StringBuilder links = new StringBuilder();
    for (int i = 0; i < points; i++) {
      double along = (double) i / (points - 1); // 0 at the right end, 1 at the left end
      double y = rightEndY + along * (leftEndY - rightEndY);
      double height = lowestHeight + (endHeight - lowestHeight) * Math.pow(2 * along - 1, 2);
      positions.append(String.format(Locale.ROOT, "%.4f %.4f %.4f ", x, y, height));
      if (i > 0) {
        links.append(i - 1).append(' ').append(i).append(' ');
      }
    }
    return """
        <flexcomp name="chain" type="direct" dim="1" radius="0.0095" mass="2.6"
            point="%s" element="%s">
          <edge equality="true" solref="0.002 1" solimp="0.99 0.999 0.0005" damping="0.02"/>
          <contact selfcollide="none" %s/>
          <pin id="0 %d"/>
        </flexcomp>
        """
        .formatted(
            positions, links, FieldMaterialPreset.CHAIN.contactAttributes(), points - 1);
  }
```

Keep the `<edge>` line as it is. Without its numbers, the chain stretches like rubber, and a robot that pulls on it stays on the floor. `pin` holds the first and the last point in place. `mass` is in kilograms.

A chain takes more computing time than all the other parts of a field. If the simulation is too slow, use 14 points.

**Check it:** `world.getFieldParts().getNames()` contains `chain_1`.

**If it does not work:** If there is no `chain_1`, `mjcfFieldFragment()` does not call `chain()`. If you see `Could not load season field 'kickoff'`, the end of the message names the mistake.
{% endstep %}

{% step %}
### Door

A door is a body with a hinge. This one is `1 m` wide and stands between two posts. It opens to both sides, and a spring closes it again.

```java
  private static String door() {
    FieldMaterialPreset aluminum = FieldMaterialPreset.ALUMINUM;
    return FieldPartMjcf.box("door_post_right", new Translation3d(11, 5.42, 0.6), 0.1, 0.1, 1.2, aluminum)
        + FieldPartMjcf.box("door_post_left", new Translation3d(11, 6.58, 0.6), 0.1, 0.1, 1.2, aluminum)
        + FieldPartMjcf.hinged(
            "door",
            new Translation3d(11, 5.5, 0.6), // the hinge
            new Translation3d(0, 0, 1), // its direction, here straight up
            -90, // how far it opens to one side, in degrees
            90, // and to the other side
            10, // spring
            4, // damping
            FieldPartMjcf.box(
                "door_panel", new Translation3d(0, 0.5, 0), 0.04, 1, 1, 5, FieldMaterialPreset.HDPE));
  }
```

The panel is measured from the hinge, and weighs `5 kg`. For a flap that hangs from above, put the hinge at the top edge, use `(0, 1, 0)` as its direction, and move the panel below the hinge.

Leave `3 cm` between the door and each post. The edge of the door swings out by half its thickness, here `2 cm`. If it hits the post, the door gets stuck half open.

**Check it:** Drive through the door. It swings open and closes behind the robot. This returns where it is: `world.getFieldParts().getPose("door", FieldOrigin.BLUE)`.

**If it does not work:** If the door stops half open, move the posts farther away. If it does not close, use a stronger spring.
{% endstep %}
{% endstepper %}

The materials `STEEL` and `CHAIN` have a stiff contact that holds a heavy robot. Their friction is `0.45` and `0.40`. The first is close to published values for dry steel, and the second is a guess. The weights of the chain and the door are estimates too. Nobody has compared this with a real field yet.

## Try it with a simple climber

The built-in robot cannot climb, because it is a box without a hook. You need a [custom robot](load-a-custom-cad-robot.md) from an MJCF file. This one is a box with a hook that moves up and down. It is enough to try a new field before your own robot is ready.

Save it as `src/main/deploy/climber.xml`:

```xml
<mujoco>
  <worldbody>
    <body name="robot">
      <freejoint/>
      <geom type="box" size="0.35 0.35 0.08" pos="0 0 0.14" mass="47"/>
      <body name="hook" pos="0 0 0.35">
        <joint name="climber_joint" type="slide" axis="0 0 1" range="0 1.5" armature="5"/>
        <geom type="box" size="0.008 0.15 0.15" pos="-0.033 0 -0.15" mass="3"/>
        <geom type="box" size="0.041 0.15 0.008" pos="0 0 0" mass="1"/>
        <geom type="box" size="0.008 0.15 0.03" pos="0.033 0 -0.03" mass="1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="climber" joint="climber_joint" kp="60000" kv="3000" forcerange="-1500 1500"/>
  </actuator>
</mujoco>
```

This robot program raises the hook, drives to the bar, and pulls the robot up:

```java
package first.robot;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.framework.TimedRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Filesystem;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.scene.RobotModel;
import yaps.core.telemetry.TelemetryVerbosity;

public class Robot extends TimedRobot {
  private SimWorld world;

  @Override
  public void simulationStart() {
    RobotModel model =
        RobotModel.fromMjcf(
            Filesystem.getDeployDirectory().toPath().resolve("climber.xml"), "robot");
    world =
        new SimWorld(
            new SimWorldConfig(new RobotSimConfig().withRobotModel(model))
                .withSeasonField("kickoff")
                .withFieldOrigin(FieldOrigin.BLUE) // the corner that you measured from
                .withNativeRequired(true)
                .withTelemetry("YAPS", TelemetryVerbosity.MID));
    // 1 m in front of the bar. For the chain, use 7.27 and 2.1.
    world.setSimPose(new Pose2d(5.5, 2.1, new Rotation2d()));
  }

  @Override
  public void simulationPeriodic() {
    double seconds = world.getSimulationTime().in(Seconds);

    // Raise the hook, drive until its back touches the bar, then pull down slowly.
    double speed = seconds > 1.5 && seconds < 5.0 ? 0.5 : 0.0;
    double hookHeight = seconds < 6.0 ? 0.6 : Math.max(0.1, 0.6 - 0.2 * (seconds - 6.0));

    world.setFieldRelativeChassisSpeeds(new ChassisVelocities(speed, 0.0, 0.0));
    world.getRobot(0).setMotorCommand("climber", hookHeight);
    world.simIterate();
    world.updateTelemetry();
  }
}
```

**Check it:** After 12 seconds, the robot hangs. `world.getSimPose3d().getZ()` is about `0.26` on the bar and `0.25` on the chain. It can sway for a minute or longer.

**If it does not work:**

* **The robot stays on the floor**: The hook missed, or the motor is too weak. `forcerange` is in newtons and has to be larger than the weight of the robot, `9.81` times its kilograms.
* **The hook passes through the bar**: Its shapes need contact. Remove `contype="0" conaffinity="0"` from the hook in your own file.
* **The robot falls down again**: The motor has to keep its command. YAPS has no brake or ratchet, so a `<motor>` with the command `0` lets go.
* **The robot hangs at an angle**: The hook is not above the center of mass. A real robot does that too.

These commands do not draw current from the simulated battery. To run a climber with the voltage of your motor controllers, and to drain the battery with it, use [`MechanismMotor`](../../api-reference/mechanism-sim.md) with a `<motor>` actuator.

{% hint style="warning" %}
**Wheels have no grip on steps and platforms.** Robots can stand on a box from your field pack, but not drive on it. Wheels grip only the carpet and a `FieldRamp`.
{% endhint %}

## Add ramps, goals and the game piece

Implement [`ArenaFieldProvider`](../../api-reference/season-field-provider.md#arenafieldprovider) instead of `SeasonFieldProvider`. It adds three methods:

* **`arenaField()`**: Ramps that robots can climb, funnels that count scored pieces, nets, and walls that bend.
* **`gamePieceRadius()`** and **`gamePieceMass()`**: Size and mass of the new game piece.

Use a `FieldRamp` for every slope that robots drive on. Their wheels have no grip on slopes from the manifest or the MJCF.

[`RebuiltField`](https://github.com/Yet-Another-Software-Suite/YAPS/blob/main/yaps-core/src/main/java/yaps/fieldpack/rebuilt/RebuiltField.java) and [`RebuiltSeasonFieldProvider`](https://github.com/Yet-Another-Software-Suite/YAPS/blob/main/yaps-core/src/main/java/yaps/fieldpack/rebuilt/RebuiltSeasonFieldProvider.java) show a complete pack, the one behind `withSeasonField("rebuilt")`.

## Bake a reviewable field file

This step is optional. It helps when several people measure the field, because a hash shows whether someone changed a number.

Copy `examples/custom-season-field/arena-spec.json` in the YAPS repository, enter your numbers, and run the field baker from the root of the repository:

```sh
PYTHONPATH=tools/field-baker python3 -m field_baker.cli \
  --spec examples/custom-season-field/arena-spec.json \
  --out build/season-field-pack
```

It checks the numbers and prints a hash. Pass the `colbin_sha256` to `SeasonFieldManifest` in place of `"measured-by-hand"`. YAPS does not read the two files that the tool writes, so the values in your Java class are the ones that count.
