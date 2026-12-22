# Run a 6-robot compliant arena

Use [`YapsWorld.createArena(...)`](../../api-reference/runtime-and-adapters.md) and [`ArenaFieldSpec`](../../api-reference/scene-and-compliant-arena.md) to simulate 6 colliding robots, 4 driveable 3D Bump ramps, flexing polycarbonate perimeter walls, 6-panel hexagonal Hub funnels, compliant backstop nets, and up to 504 game pieces at 500 Hz.

## Before you start

* Install `vendordep/YAPS.json` in your WPILib 2027 project and pass `--enable-native-access=ALL-UNNAMED` to simulation `JavaExec` tasks.
* Ensure [`YapsNativeLoader.resolveLibraryPath()`](../../api-reference/runtime-and-adapters.md) finds `yaps_native` (or fall back to `YapsWorld.createHeadlessArena(...)` in pure-JVM unit tests).

{% stepper %}
{% step %}
### Build the compliant `ArenaFieldSpec`

Call `ArenaFieldSpec.rebuilt2026Default(16.54, 8.07)` (or construct your own `ArenaFieldSpec` with custom `PerimeterSpec`, `BumpRamp`, and `HubFunnel` records using [`FieldMaterialPreset`](../../api-reference/scene-and-compliant-arena.md)).

The REBUILT carpet is `8.07 m` wide, and `rebuilt2026Default` places its walls at that width. The default field pack, `StandardArenaFieldProvider`, describes a generic `8.21 m` arena. It still sets the Center-origin offset and the out-of-bounds limits, so use the Blue-origin topics with a REBUILT field.

**Check it:** `fieldSpec.ramps().size()` is `4` and `fieldSpec.funnels().size()` is `2`.
{% endstep %}

{% step %}
### Open the 6-robot, 504-game-piece `YapsWorld` arena

Pass your [`RobotSimulationConfig`](../../api-reference/config-and-verification.md), resolved native library path, robot count (`6`), game-piece pool size (`504`), ball radius (`0.075 m`), ball mass (`0.2155 kg`), static tower obstacles, and `fieldSpec` into `YapsWorld.createArena(...)`. YAPS automatically sizes a MuJoCo 4.1.0 `mju_threadpool` worker pool (`clamp(cores / 2, 1, 8)`).

**Check it:** `world.robotCount()` returns `6` and `world.gamePieceCount()` returns `504`.
{% endstep %}

{% step %}
### Spawn, launch, and poll scored game pieces

Stage active field balls with `world.setGamePiecePose(index, x, y, z, true)`, park held or reserve balls out of play with `world.parkGamePiece(index)`, launch shots in 3D with `world.launchGamePiece(index, x, y, z, vx, vy, vz)` (add `wx, wy, wz` in rad/s for spin), and detect Hub funnel captures each tick with `world.pollFunnelCaptures(fieldSpec.funnels(), capturedAlliances)`.

`pollFunnelCaptures(...)` parks two kinds of balls: those that dropped into a Hub funnel, and those that left the field. Its return value counts both. Only scored balls add an entry to `capturedAlliances`, so count those entries to keep score.

**Check it:** Each scored ball adds `"BLUE"` or `"RED"` (upper case) to `capturedAlliances`. Parked balls start at `z = +50.05 m` (ball center) and settle onto the `parking_floor` at `z = +49.85 m`, far outside the field.
{% endstep %}

{% step %}
### Publish compact Blue-origin telemetry to AdvantageScope v27

Create `YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS").withBlueOriginCompact(7)` and call `telemetry.publishArena(world, snapshot)` once per 20 ms robot loop.

**Check it:** Full 160-second `.wpilog` recordings stay under `75 MiB` (opening in AdvantageScope v27 without a large-file modal), `world.maxPerimeterFlexMeters()` stays within `0.035 m`, and all 6 robots climb the 16.4-degree Bump ramps without flipping.
{% endstep %}
{% endstepper %}

## The complete file

```java
package first.robot.sim;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.networktables.NetworkTableInstance;
import yaps.adapters.wpilib.YapsAdvantageScopeTelemetry;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.scene.ArenaFieldSpec;

public final class CompliantArenaSim implements AutoCloseable {
  private final ArenaFieldSpec fieldSpec = ArenaFieldSpec.rebuilt2026Default(16.54, 8.07);
  private final YapsWorld world;
  private final YapsAdvantageScopeTelemetry telemetry;
  private final List<String> capturedAlliances = new ArrayList<>();

  public CompliantArenaSim() {
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(60.0, 40.0)
            .withBrownoutVoltageVolts(6.8)
            .build();
    List<YapsWorld.ArenaObstacle> towers =
        List.of(
            new YapsWorld.ArenaObstacle(0.90, 3.55, 1.45, 4.52, 1.98),
            new YapsWorld.ArenaObstacle(15.09, 3.55, 15.64, 4.52, 1.98));
    this.world =
        YapsNativeLoader.resolveLibraryPath()
            .map(lib -> YapsWorld.createArena(config, lib, 6, 504, 0.075, 0.2155, towers, fieldSpec))
            .orElseGet(() -> YapsWorld.createHeadlessArena(config, 6, 504, 0.075));
    this.telemetry =
        YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS")
            .withBlueOriginCompact(7);
  }

  public YapsWorldSnapshot stepMatchTick(
      final double vxMps, final double vyMps, final double omegaRadPerSec) {
    world.setHolonomicDriveTarget(vxMps, vyMps, omegaRadPerSec);
    YapsWorldSnapshot snapshot = world.stepRobotPeriod();
    capturedAlliances.clear();
    world.pollFunnelCaptures(fieldSpec.funnels(), capturedAlliances);
    telemetry.publishArena(world, snapshot);
    return snapshot;
  }

  @Override
  public void close() {
    telemetry.close();
    world.close();
  }
}
```
