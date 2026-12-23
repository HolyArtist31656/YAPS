# Run a 6-robot compliant arena

Simulate a full 2026 match: 6 robots that collide, 504 FUEL balls, ramps, walls that bend and Hubs that score. It uses [`SimWorld`](../../api-reference/sim-world.md) and the `"rebuilt"` field pack.

## Before you start

* Install `vendordep/YAPS.json` in your WPILib 2027 project.
* Pass `--enable-native-access=ALL-UNNAMED` to simulation `JavaExec` tasks.

{% stepper %}
{% step %}
### Select the field

Call `withSeasonField("rebuilt")`. It sets up the `16.54 m` by `8.07 m` field with four Bumps, both Hubs and both Towers. The balls get the size and mass of FUEL.

For your own ramps, funnels or walls, pass an [`ArenaFieldConfig`](../../api-reference/scene-and-compliant-arena.md) to `withField(...)`. For another game, write a [field pack](kickoff-field-pack.md).

**Check it:** `config.getFieldConfig().get().ramps().size()` is `4`.
{% endstep %}

{% step %}
### Open the world

Set `withRobotCount(6)` and `withGamePieceCount(504)`, and pass the config to `new SimWorld(...)`. Large worlds use several CPU cores on their own.

Add `withNativeRequired(true)`. Without MuJoCo, only your own robot would move and nothing would collide. This way you get an exception that says what is missing.

**Check it:** `world.getRobotCount()` returns `6`.
{% endstep %}

{% step %}
### Place, launch and score balls

All balls start parked outside the field. `getGamePieces().place(...)` puts one on the carpet, and `launch(...)` shoots one.

Call `pollScored()` every robot period. It returns the balls that fell into a Hub since the last call, with the alliance that scored. `pollOutOfBounds()` takes balls that left the field out of play.

**Check it:** Place a ball at `(4.62, 4.035, 2.0)`, above the blue Hub. Within two seconds, `pollScored()` returns it with `AllianceColor.BLUE`.
{% endstep %}

{% step %}
### Watch it in AdvantageScope

Set `withTelemetry("YAPS", TelemetryVerbosity.HIGH)` and call `updateTelemetry()` after `simIterate()`. The poses of 504 balls make large logs. `withGamePiecePeriod(...)` publishes them less often.

**Check it:** The walls in `FlexingFieldPanelsBlueOrigin` move when a robot hits them. `MaxPerimeterFlexMm` shows how far.
{% endstep %}
{% endstepper %}

## The complete file

```java
package first.robot.sim;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Milliseconds;

import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.field.AllianceColor;
import yaps.core.runtime.SimGamePieces.ScoredGamePiece;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;

public final class CompliantArenaSim implements AutoCloseable {
  private final SimWorld world;
  private int blueScore;
  private int redScore;

  public CompliantArenaSim() {
    RobotSimConfig robot =
        new RobotSimConfig()
            .withMass(Kilograms.of(55.0))
            .withTrackWidth(Meters.of(0.58))
            .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
            .withStatorCurrentLimit(Amps.of(60.0))
            .withSupplyCurrentLimit(Amps.of(40.0));
    world =
        new SimWorld(
            new SimWorldConfig(robot)
                .withSeasonField("rebuilt")
                .withRobotCount(6)
                .withGamePieceCount(504)
                .withNativeRequired(true)
                .withTelemetry("YAPS", TelemetryVerbosity.HIGH)
                .withGamePiecePeriod(Milliseconds.of(100)));
  }

  /** Call this every 20 ms. */
  public void update(ChassisVelocities fieldRelativeSpeeds) {
    world.setFieldRelativeChassisSpeeds(fieldRelativeSpeeds);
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
