---
description: >-
  Put up to 6 robots and 504 FUEL on the 2026 field, launch and score balls, and
  keep the logs small.
icon: users
---

# How do I simulate multi-robot arenas and game pieces?

Set the number of robots and game pieces in [`SimWorldConfig`](../../api-reference/sim-world-config.md), and use [`getGamePieces()`](../../api-reference/sim-game-pieces.md) to launch, place and score them.

This guide builds a full 2026 match: 6 robots that collide, 504 FUEL, ramps, walls that bend and Hubs that count.

{% stepper %}
{% step %}
### Select the field

Call `withSeasonField("rebuilt")`. The name is also in the constant `RebuiltField.FIELD_ID`. It sets up the `16.54 m` by `8.07 m` field with four Bumps, both Hubs and both Towers. The balls get the size and mass of FUEL.

For your own ramps, funnels or walls, pass an [`ArenaFieldConfig`](../../api-reference/arena-field-config.md) to `withField(...)`. For another game, [write a field pack](kickoff-field-pack.md).

**Check it:** `worldConfig.getFieldConfig().orElseThrow().ramps().size()` is `4`.

**If it does not work:** `there is no field pack` means that the name has a typo. The message lists the names that exist.
{% endstep %}

{% step %}
### Add robots and game pieces

Set `withRobotCount(6)` and `withGamePieceCount(504)`. Robot `0` is yours. Drive the others with `world.getRobot(index)`.

Add `withNativeRequired(true)`. Without MuJoCo, nothing would collide, and you might not notice. This way, you get an exception that says what is missing.

**Check it:** `world.getRobotCount()` returns `6`.

**If it does not work:** If the simulation is slower than real time, start with `100` balls. Large worlds use several CPU cores.
{% endstep %}

{% step %}
### Launch, place and score balls

All balls start parked, which means outside the field and out of play.

* **`launch(position, velocity)`**: Shoots the next parked ball and returns its number. It returns `-1` if no ball is left.
* **`place(index, position)`**: Puts one ball on the field, at rest.
* **`pollScored()`**: Returns the balls that fell into a Hub since the last call, each with the alliance that scored.
* **`pollOutOfBounds()`**: Takes balls off that left the field, and returns their numbers.

Call both `poll` methods in every loop. Scored balls are parked again, so you can reuse them.

**Check it:** Place a ball at `(3.65, 0.0, 2.0)`, above the blue Hub. Within two seconds, `pollScored()` returns it with `AllianceColor.BLUE`.

**If it does not work:** If the ball hangs in the air, `simIterate()` does not run or MuJoCo is missing.
{% endstep %}

{% step %}
### Keep the log small

The poses of 504 balls make large logs. `withGamePiecePeriod(Milliseconds.of(140))` publishes them 7 times per second instead of 50.

**Check it:** Drag `YAPS/GamePiecesCenterRed` onto the 3D Field tab of AdvantageScope and choose **Game Piece**. All balls in play appear.

**If it does not work:** If no ball appears, all of them are still parked. Launch or place some first.
{% endstep %}
{% endstepper %}

## The complete file

```java
package first.robot;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Milliseconds;

import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.AllianceColor;
import yaps.core.runtime.SimGamePieces.ScoredGamePiece;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;
import yaps.fieldpack.rebuilt.RebuiltField;

public final class MatchSimulation implements AutoCloseable {
  private final SimWorld world;
  private int blueScore;
  private int redScore;

  public MatchSimulation() {
    RobotSimConfig robotConfig = new RobotSimConfig().withMass(Kilograms.of(56));
    world =
        new SimWorld(
            new SimWorldConfig(robotConfig)
                .withSeasonField(RebuiltField.FIELD_ID)
                .withRobotCount(6)
                .withGamePieceCount(504)
                .withNativeRequired(true)
                .withTelemetry("YAPS", TelemetryVerbosity.HIGH)
                .withGamePiecePeriod(Milliseconds.of(140)));
  }

  /** Shoots from the start position of robot 0 into the blue Hub. */
  public void shoot() {
    world
        .getGamePieces()
        .launch(new Translation3d(6.27, 0.0, 0.7), new Translation3d(-2.8, 0.0, 6.0));
  }

  /** Call this every 20 ms. */
  public void update(ChassisVelocities myRobot, ChassisVelocities opponent) {
    world.setFieldRelativeChassisSpeeds(myRobot);
    world.getRobot(1).setFieldRelativeChassisSpeeds(opponent);
    world.simIterate();

    for (ScoredGamePiece piece : world.getGamePieces().pollScored()) {
      if (piece.alliance() == AllianceColor.BLUE) {
        blueScore++;
      } else {
        redScore++;
      }
    }
    world.getGamePieces().pollOutOfBounds();
    world.updateTelemetry();
  }

  public int getBlueScore() {
    return blueScore;
  }

  public int getRedScore() {
    return redScore;
  }

  @Override
  public void close() {
    world.close();
  }
}
```

The [example project](https://github.com/Yet-Another-Software-Suite/YAPS/tree/main/examples/swerve-sim) drives laps on this field and shoots once per lap.
