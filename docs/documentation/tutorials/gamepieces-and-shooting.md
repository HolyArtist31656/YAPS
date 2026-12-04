# Game pieces and 3D shooting

Foam rings, hollow balls, and polymer tubes compress, bounce, and curve in mid-air. YAPS models both compliant contact (`yaps.core.gamepiece`) and 3D spinning flight (`yaps.core.aerodynamics`).

## Drag crisis and saturating Magnus lift

A simple textbook Magnus formula assumes lift grows forever with spin speed. In reality, Alan M. Nathan's 2008 measurements showed that lift flattens out at high spin ratios. YAPS combines Morrison's all-Reynolds drag correlation with saturating Nathan Magnus lift, spin decay, buoyancy, and added mass.

![Three-panel aerodynamics plot showing Morrison sphere drag crisis, Nathan saturating Magnus lift versus naive linear lift, and 24 cm foam ball flight arcs for backspin, no spin, and topspin](../.gitbook/assets/morrison-drag-and-magnus-curves.png)

Look at the right-hand panel above:

* **Backspin (`-80 rad/s`)** lifts the ball upward and extends range to nearly 20 meters.
* **No spin (`0 rad/s`)** drops roughly 2.5 meters shorter.
* **Topspin (`+80 rad/s`)** pushes the ball down and cuts range sharply.

## Compliant contact and intake rollers

* **`HuntCrossleyContactModel`**: Computes nonlinear Hertzian indentation with hysteresis damping and zero artificial sticky tension when separating.
* **`CompliantIntakeRollerModel`**: Couples roller gap compression, surface slip speed, and opposing reaction torque on the intake shaft.
* **`UnilateralClimberCableModel`**: Applies positive tension only when stretched beyond free length, with zero push force when slack.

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
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FOAM_SPHERE);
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

**Check it:** Switching the Y spin from `-80.0` (backspin) to `+80.0` (topspin) reduces the predicted range by several meters.
