---
description: >-
  How balls fly, bounce and roll in YAPS, and why backspin carries a shot
  farther.
icon: baseball
---

# Ball flight and game-piece contact

A simulated ball feels gravity, air drag and spin. It bounces off the field, off robots and off other balls. MuJoCo calculates all of this for the balls of a [`SimWorld`](../../api-reference/sim-world.md).

## Air slows a shot down

**Drag** is the force of the air against the ball. It grows with the square of the speed, so a ball at `12 m/s` feels four times the drag of one at `6 m/s`. A light, large ball like FUEL loses much of its speed on a long shot.

This is why a formula from physics class, which leaves out the air, aims too low.

## Spin bends the path

A spinning ball pulls air around with it. This pushes the ball to the side, and is called the **Magnus effect**.

* **Backspin**: The ball rises and flies farther.
* **No spin**: The ball lands shorter.
* **Topspin**: The ball dives.

Give a launch a spin in rad/s, around the axes of the field. For a shot toward `+X`, backspin is a negative Y value. This shot flies toward the red wall, which is `-X`, so its backspin is positive:

```java
// Shoot ball 0 at 10 m/s and 45 degrees, with 40 rad/s of backspin.
world
    .getGamePieces()
    .launch(
        0,
        new Translation3d(5.27, 2.035, 0.6),
        new Translation3d(-7.07, 0.0, 7.07),
        new Translation3d(0.0, 40.0, 0.0));
```

In tests with real balls, the lift levels off at high spin. In MuJoCo, it keeps growing. Up to about `75 rad/s`, the difference in range stays within 2% at `10 m/s`. Above that, simulated balls fly too far.

If your shooter gives the ball more spin than that, let the lift level off:

```java
SimWorldConfig worldConfig =
    new SimWorldConfig(robotConfig)
        .withGamePieceCount(24)
        .withAerodynamics(AerodynamicsMode.SATURATING_NATHAN);
```

More backspin then always makes the ball rise higher, but each extra rad/s adds less. It does not always add range. On steep shots, the lift also pushes the ball back. The strength of the lift is a general value for foam balls. Nobody has measured it for FUEL yet.

For aiming calculations with high spin, use [`ProjectileAerodynamicsModel`](../../api-reference/standalone-models.md#ball-flight-models). It includes the leveling off, and runs without a world.

## Balls bounce and roll

The bounce is set to measured values. FUEL dropped from `1 m` onto carpet comes back up to about `0.4 m`. A rolling ball loses about `1 m/s` of speed every second.

When a ball is between a robot and a wall, both push on it. It squeezes a little and can jam or slip out, as on the field.

## Every ball can be a little different

Real FUEL varies. The [2026 Scoring Element Whitepaper](https://community.firstinspires.org/hubfs/blog/frc/2026-scoring-element-whitepaper-am.pdf) measured how much balls differ when new, and how the foam changes with use. To simulate that:

```java
RobotSimConfig robotConfig =
    new RobotSimConfig()
        .withGamePieceVariation(GamePieceVariationSpec.foamBallProductionAndAging())
        .withSeed(2026);
```

Now the same shot lands in slightly different places for different balls. The same seed always gives the same set of balls.

## What YAPS leaves out

* **Intake wheels**: The robot has no intake. Your code decides when a ball is picked up, and calls `park(index)`.
* **Deep squeezing**: Balls stay round. [`DeformableGamePieceMjcfBuilder`](../../api-reference/standalone-models.md#mjcf-builders) makes soft ones for separate experiments.
* **Headless worlds**: Without MuJoCo, balls stay where you put them. Only `launchProjectile(...)` works there.
