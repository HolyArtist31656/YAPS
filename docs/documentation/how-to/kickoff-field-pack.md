# Bake a season field pack in 48 hours

A field pack puts the field of a new game into your simulation. Robots and game pieces collide with everything in it. You write one Java class and register it, without changing YAPS.

This guide uses Java's `ServiceLoader`, which finds classes listed in a text file. It takes the obstacles from a JSON file that you can check in and review.

{% stepper %}
{% step %}
### Write down the field

Copy `examples/custom-season-field/arena-spec.json`. Enter the length, width and carpet friction, the number of AprilTags, and a box for each solid part.

Measure from the corner at the right end of the blue alliance wall. X points to the red alliance, and Y points to the left. `half_x`, `half_y` and `half_z` are half the size of a box.

Keep the places free where the robots start. They stand `2 m` from each alliance wall, in the middle of the field and `1.8 m` to the left and right of it.

**Check it:** Every box has positive half sizes. A box on the floor has `center_z` equal to `half_z`.
{% endstep %}

{% step %}
### Bake the file

Run the field baker from the root of the YAPS repository:

```sh
PYTHONPATH=tools/field-baker python3 -m field_baker.cli \
  --spec examples/custom-season-field/arena-spec.json \
  --out build/season-field-pack
```

It checks your numbers and prints a hash of them. YAPS does not read the two files that it writes, so you enter the values in Java in the next step. Use the hash to see later whether someone changed the field.

**Check it:** Running the command twice prints the same `colbin_sha256`.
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
        "paste colbin_sha256 here",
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

`mjcfFieldFragment()` is for shapes that are not upright boxes. Write the elements without `<mujoco>` or `<worldbody>` around them. Angles are in degrees. Do not repeat the boxes from the manifest.

**Check it:** The project builds.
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
* **The robot drives through the post**: The simulation runs without MuJoCo. Look for a warning in the console, and see [Without MuJoCo](../../api-reference/sim-world.md#without-mujoco).
{% endstep %}
{% endstepper %}

## Add ramps, goals and the game piece

Implement [`ArenaFieldProvider`](../../api-reference/sensors-and-field-spi.md#arenafieldprovider) instead of `SeasonFieldProvider`. It adds three methods:

* **`arenaField()`**: Ramps that robots can climb, funnels that count scored pieces, nets, and walls that bend.
* **`gamePieceRadius()`** and **`gamePieceMass()`**: Size and mass of the new game piece.

Use a `FieldRamp` for every slope that robots drive on. Their wheels have no grip on slopes from the manifest or the MJCF.

[`RebuiltField`](https://github.com/HolyArtist31656/YAPS/blob/main/yaps-core/src/main/java/yaps/fieldpack/rebuilt/RebuiltField.java) and [`RebuiltSeasonFieldProvider`](https://github.com/HolyArtist31656/YAPS/blob/main/yaps-core/src/main/java/yaps/fieldpack/rebuilt/RebuiltSeasonFieldProvider.java) show a complete pack, the one behind `withSeasonField("rebuilt")`.
