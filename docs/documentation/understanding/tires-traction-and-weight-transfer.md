---
description: >-
  Why a simulated robot slips, why turning costs acceleration, and when a tall
  robot tips over.
icon: tire
---

# Tires, traction and weight transfer

A swerve robot can only push as hard as its tires grip the carpet. YAPS calculates that limit for each wheel, 1000 times per second.

## Grip depends on load

A tire pushes harder when more weight rests on it. The highest force before it slips is:

`grip = friction coefficient * load on the wheel`

The **friction coefficient** says how well the tread grips. The default tread, `BILLET_BLUE_NITRILE`, has `1.15` along the wheel and `1.08` across it. Grippy treads reach about `2`. All values are listed in [Wheel and battery presets](../../api-reference/wheel-and-battery-presets.md).

At rest, each wheel of a `56 kg` robot carries a quarter of the weight, about `137 N`. With the default tread, one wheel can push with about `158 N`.

## The load moves when you accelerate

The tires push at the carpet, but the weight of the robot acts higher up, at its **center of mass**. This is the balance point of the whole robot.

When you accelerate, load moves to the rear wheels. When you brake, it moves to the front wheels. In a turn, it moves to the outside. You feel the same in a car.

<figure><img src="../.gitbook/assets/yaps-friction-ellipse.svg" alt="On the left, a robot that accelerates forward: its rear wheel carries more load, its front wheel less. On the right, a large ellipse for the rear wheel and a small one for the front wheel, with F_long along the wheel and F_lat across it. The same force arrow ends inside the large ellipse and outside the small one."><figcaption><p>The same force can be fine for one wheel and too much for another.</p></figcaption></figure>

## Each wheel shares its grip between two directions

`F_long` is the force along the wheel, for speeding up and braking. `F_lat` is the force across it, for turning. A tire cannot give the full amount of both at once.

Drawn as a picture, the limit is an ellipse. Every force inside the ellipse grips. If your code asks for a force outside, the wheel slips, and YAPS shortens the force to the edge.

This explains three things that you see in simulation and on the field:

* A robot that turns hard accelerates more slowly.
* Worn wheels make autonomous paths less accurate. The preset for worn Colson wheels has `0.65`, against `0.95` for fresh ones.
* A higher current limit does not help once the wheels slip.

## Plastic grips less than carpet

On a ramp of HDPE plastic, wheels keep only 0.42 of their carpet grip. A robot climbs it more slowly, and slides more easily. This number is [an estimate](../../api-reference/arena-field-config.md#fieldramp). Carpeted ramps grip like the carpet.

## When a robot tips

A robot starts to tip when its acceleration passes this value:

`9.8 * (half the wheel spacing) / (height of the center of mass)`

For wheels `0.60 m` apart and a height of `0.45 m`, that is `6.5 m/s^2`. Grippy tread can reach that. At the default height of `0.154 m`, the limit is `19 m/s^2`, so a normal robot slips first.

Read the height from your CAD, and set it:

```java
RobotSimConfig robotConfig =
    new RobotSimConfig()
        .withWheel(SwerveWheelPreset.VEX_GRIP_V2)
        .withStatorCurrentLimit(Amps.of(120))
        .withSupplyCurrentLimit(Amps.of(70))
        .withCenterOfMassHeight(Meters.of(0.45));
```

If you ask this robot for `3.5 m/s` from a stop, its front wheels lift off the carpet. With `0.154 m`, they stay down. Tipping needs MuJoCo. Headless worlds are flat.

## What YAPS leaves out

* **Steering motors**: The wheels turn to their angle at once.
* **Ramps from your own MJCF**: Wheels grip only on the carpet and on [`FieldRamp`](../../api-reference/arena-field-config.md#fieldramp) objects. Other slopes lift the robot, and its wheels lose traction.
* **Lifted wheels**: A wheel more than `25 mm` above the ground has no grip at all.
