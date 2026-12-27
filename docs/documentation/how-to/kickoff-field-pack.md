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
