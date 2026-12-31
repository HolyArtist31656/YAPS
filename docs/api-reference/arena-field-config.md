---
description: Bending walls, ramps, scoring funnels and nets, and the ready-made 2026 field.
icon: map
---

# ArenaFieldConfig and RebuiltField

The parts of a field that bend, score or can be driven on. Solid boxes are [`FieldObstacle`](season-field-provider.md#fieldobstacle) objects instead.

**Package:** `yaps.core.field`

**Used by:** [`SimWorldConfig.withField(...)`](sim-world-config.md#field) and [`ArenaFieldProvider`](season-field-provider.md#arenafieldprovider)

All positions are in meters from the blue origin, whatever `withFieldOrigin(...)` says. A wrong value throws an `IllegalArgumentException` that names it.

## RebuiltField

`yaps.fieldpack.rebuilt.RebuiltField` is the 2026 field. For all of it at once, use `withSeasonField(RebuiltField.FIELD_ID)`.

* **`createConfig()`** (`ArenaFieldConfig`): Bending walls, four Bumps of HDPE plastic, two Hubs and the nets behind them.
* **`defaultObstacles()`** (`List<FieldObstacle>`): The Tower of each alliance as a solid box, `1.14 m` deep, `1.25 m` wide and `1.988 m` high.
* **`towerObstacles(ClimbDetail)`** and **`towerMjcf(ClimbDetail)`**: The Towers at a level of detail, as boxes or as MJCF. One of the two is always empty.
* **`FIELD_ID`**: The name `"rebuilt"`.
* **`FIELD_LENGTH`** and **`FIELD_WIDTH`**: `16.54048 m` and `8.06958 m`, which are the 651.2 in and 317.7 in of the game manual. The welded AprilTag layout of WPILib has `16.541 m` and `8.069 m`.
* **`TOWER_REACH`**: `1.14 m` from the alliance wall to the front of a Tower.
* **`FUEL_RADIUS`** and **`FUEL_MASS`**: `0.075 m` and `0.2155 kg`.

### ClimbDetail

The shape of the Towers, in `yaps.fieldpack.rebuilt`. Pass it to the field pack:

```java
new SimWorldConfig(robotConfig)
    .withSeasonField(new RebuiltSeasonFieldProvider(ClimbDetail.HIGH_FIDELITY));
```

* **`FAST_BOUNDING_BOX`**: One solid box around each Tower. The default, also of `withSeasonField("rebuilt")`. Nothing can climb it.
* **`HIGH_FIDELITY`**: Three round `STEEL` rungs per Tower, with their centers `0.686 m`, `1.143 m` and `1.600 m` above the carpet, on two uprights with feet and arms. A [custom robot](robot-model.md) with a hook can hang from them.

With `HIGH_FIDELITY`, robots and balls can get in between the parts. The built-in chassis is 2 cm wider than the gap between the uprights, but it can still squeeze through. The thin floor plate, the diagonal braces and the corner plates of the real Tower are missing.

Both shapes stand where the real Towers do, `0.29 m` to the right of the middle of the wall, seen from behind it. The blue Tower is centered at `y = 3.746 m`, on AprilTag 31. The red Tower is centered at `y = 4.324 m`, on AprilTag 15.

## ArenaFieldConfig

* **`new ArenaFieldConfig(fieldLengthMeters, fieldWidthMeters, perimeter, ramps, funnels, backstopNets)`**: `perimeter` may be `null`. The world then has four rigid walls.
* **`toMjcf()`** (`String`): The parts as MJCF. `SimWorld` calls it for you.

## PerimeterConfig

Four walls that robots can push outward.

* **`allianceWallHeightMeters`** and **`sideWallHeightMeters`**: Heights.
* **`stiffnessNewtonsPerMeter`** and **`dampingNewtonSecondsPerMeter`**: How hard they push back.
* **`maxDeflectionMeters`**: Farthest a wall may move. Very hard hits push it a little farther.
* **`material`**: Surface, a `FieldMaterialPreset`.

## FieldRamp

A ramp that rises along X to a crest in the middle, and falls again. Its material decides how well wheels grip it.

* **`name`**, **`centerXMeters`**, **`centerYMeters`**: Name and middle.
* **`lengthXMeters`** and **`widthYMeters`**: Size on the carpet, up and down together.
* **`crestHeightMeters`** and **`material`**: Height and surface.

Robots grip only on the carpet and on `FieldRamp` objects. On a ramp of `HDPE`, wheels keep 0.42 of their carpet grip. On all other materials they keep all of it.

The 0.42 is an estimate from secondhand friction coefficients: about 0.3 to 0.5 for wheels on HDPE, against 1.0 to 1.2 on carpet. It was not measured for YAPS.

## ScoringFunnel

Six panels that bend, around an open throat. A game piece that falls into the throat counts in `pollScored()`.

* **`name`**, **`alliance`**, **`centerXMeters`**, **`centerYMeters`**: Name, owner and middle.
* **`rimHeightMeters`** and **`throatHeightMeters`**: Heights of the upper and lower edge.
* **`topRadiusMeters`** and **`throatRadiusMeters`**: Distance from the middle to a panel at these edges.
* **`stiffnessNewtonMetersPerRadian`**, **`dampingNewtonMeterSecondsPerRadian`**, **`material`**: How the panels bend, and their surface.
* **`base`**: A `FunnelBase(widthMeters, heightMeters, deckTiltDegrees)` below the funnel, or `null` for open space.

## BackstopNet

An upright net across the X direction. It swings when something hits it. It has a `name`, a center, `widthYMeters`, `heightMeters`, a stiffness, a damping and a `material`.

## FieldMaterialPreset

Surfaces, in `yaps.core.scene`: `POLYCARBONATE`, `HDPE`, `ALUMINUM`, `STEEL`, `CHAIN`, `PLYWOOD_BUMP`, `FRC_CARPET` and `NETTING`.

`STEEL` and `CHAIN` are for parts that robots hang from. Their contact is stiff, so a hook barely creeps along a bar that is not level. The others are tuned for balls that bounce off them. The friction of `STEEL`, 0.45, is close to published values for dry steel on steel. The 0.40 of `CHAIN` is a guess. Neither was measured for YAPS.

For your own MJCF, `contactAttributes()` returns the friction and stiffness as attributes of a `<geom>`. `wheelGripFactor()` returns how much of its carpet grip a wheel keeps on a `FieldRamp` of this material.

## Example

```java
ArenaFieldConfig field =
    new ArenaFieldConfig(
        16.54,
        8.21,
        null, // rigid walls
        List.of(
            new FieldRamp("ramp", 8.27, 4.1, 1.2, 2.0, 0.15, FieldMaterialPreset.PLYWOOD_BUMP)),
        List.of(),
        List.of());
SimWorldConfig worldConfig = new SimWorldConfig(robotConfig).withField(field);
```
