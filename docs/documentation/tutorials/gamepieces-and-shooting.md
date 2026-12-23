# Game pieces and 3D shooting

Foam rings, hollow balls, and polymer tubes compress in intakes, roll across carpet, and curve in mid-air. YAPS models analytical contact and aerodynamics in pure Java (`yaps.core.gamepiece`, `yaps.core.aerodynamics`) and simulates up to 504 colliding 3D game pieces inside native MuJoCo 4.1.0 arenas.

## Drag crisis and saturating Magnus lift

A textbook linear Magnus formula assumes lift grows forever with spin rate. Alan M. Nathan's measurements showed that lift flattens out at high spin ratios. [`ProjectileAerodynamicsModel`](../../api-reference/gamepiece-and-aerodynamics.md) combines Morrison's all-Reynolds drag correlation with saturating Nathan Magnus lift, spin decay, buoyancy, and spherical added mass.

![Three-panel aerodynamics plot showing Morrison sphere drag crisis, Nathan saturating Magnus lift versus naive linear lift, and 24 cm foam ball flight arcs for backspin, no spin, and topspin](../.gitbook/assets/morrison-drag-and-magnus-curves.png)

Look at the right-hand panel above:

* **Backspin (`-80 rad/s`)**: Lifts the ball upward and extends range toward 20 meters.
* **No spin (`0 rad/s`)**: Lands roughly 2.5 meters shorter.
* **Topspin (`+80 rad/s`)**: Pushes the ball downward and cuts range sharply.

## Compliant contact, carpet rolling, and `flexcomp` deformables

`HuntCrossleyContactModel` and `CompliantIntakeRollerModel` are standalone models that you call yourself. Inside a `YapsWorld`, MuJoCo computes the contacts.

* **`HuntCrossleyContactModel`**: Computes nonlinear Hertzian indentation with hysteresis damping and zero artificial sticky tension when separating.
* **`CompliantIntakeRollerModel`**: Couples roller gap compression, surface slip speed, and opposing reaction torque on the intake shaft.
* **Native arena carpet rolling**: Inside `YapsWorld.createArena(...)`, game pieces collide against an analytic `carpet` plane (`priority="1" condim="6"`) so rolling balls settle smoothly without tunneling below `z = 0`. A FUEL ball dropped from 1 m comes back up to about 0.4 m, and a rolling one loses about 1 m/s every second.
* **`DeformableGamePieceMjcfBuilder`**: Generates MuJoCo 4.1.0 `<flexcomp type="grid">` discrete-elasticity MJCF bodies for deep compression and pinch testing when rigid spheres are not enough.

## Spin a ball in the arena

MuJoCo applies the same drag and spin lift to every arena ball. Give the launch a world-frame spin in rad/s:

```java
// Shoot toward +X at 10 m/s and 45 degrees with 40 rad/s of backspin.
world.launchGamePiece(0, 3.0, 4.0, 0.6, 7.07, 0.0, 7.07, 0.0, -40.0, 0.0);
```

At 10 m/s and 45 degrees the arena range stays within 2% of `ProjectileAerodynamicsModel` up to about 75 rad/s of backspin. MuJoCo's lift keeps growing with spin while the model's lift flattens out, so the arena ball flies farther than the model above that.

## Make every ball a little different

Real FUEL is not uniform. The [2026 Scoring Element Whitepaper](https://community.firstinspires.org/hubfs/blog/frc/2026-scoring-element-whitepaper-am.pdf) measured production spread and how the foam changes with use. Turn that on in the robot config:

```java
RobotSimulationConfig config =
    RobotSimulationConfig.builder()
        .withDeterministicSeed(2026L)
        .withGamePieceVariation(GamePieceVariationSpec.foamBallProductionAndAging())
        .build();
```

**Check it:** Two runs with the same seed give identical ball positions. Change the seed and the shots land in slightly different places.

## Complete 3D flight example

```java
package first.robot;

import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;

public final class ShooterArcExample {
  private ShooterArcExample() {}

  public static double predictBackspinRangeMeters() {
    ProjectileAerodynamicsModel model =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FUEL_SPHERE);
    ProjectileAerodynamicsModel.ProjectileFlightState state =
        new ProjectileAerodynamicsModel.ProjectileFlightState(
            new AerodynamicVector(0.0, 0.0, 1.0),
            new AerodynamicVector(14.0, 0.0, 9.0),
            new AerodynamicVector(0.0, -80.0, 0.0));

    for (int step = 0; step < 5000; step++) {
      ProjectileAerodynamicsModel.ProjectileFlightState next = model.stepRk4(state, 0.002);
      if (next.positionMeters().z() <= 0.0) {
        return next.positionMeters().x();
      }
      state = next;
    }
    return state.positionMeters().x();
  }
}
```

**Check it:** Switching the Y spin from `-80.0` (backspin) to `+80.0` (topspin) reduces the predicted landing range by several meters.
