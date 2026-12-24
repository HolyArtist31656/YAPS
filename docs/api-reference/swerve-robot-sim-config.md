---
description: A RobotSimConfig that starts with the swerve drive of the YAMS docs.
icon: robot
---

# SwerveRobotSimConfig

A [`RobotSimConfig`](robot-sim-config.md) for robots built like the swerve drive in the YAMS docs.

**Package:** `yaps.core.config`

**Extends:** [`RobotSimConfig`](robot-sim-config.md), with all of its options

**Used by:** [`SimWorldConfig`](sim-world-config.md)

## Defaults

* **Drive motor**: One NEO per module. `RobotSimConfig` has a Kraken X60.
* **Stator current limit**: `40 A`. `RobotSimConfig` has `80 A`.
* **Wheel diameter**: `4 in`.
* **Gearing**: `6.75`.
* **Track width**: `0.60 m`, for modules at `0.3 m` forward and `0.3 m` left of the center.

YAMS has no default for the mass, the tread, the battery or the supply current limit. These are the same as in `RobotSimConfig`.

YAPS does not read your YAMS config. If you change a number there, change it here too.

## Example

```java
SwerveRobotSimConfig robotConfig =
    new SwerveRobotSimConfig()
        .withMass(Pounds.of(115))
        .withTrackWidth(Inches.of(22.75));
SimWorld world = new SimWorld(new SimWorldConfig(robotConfig));
```
