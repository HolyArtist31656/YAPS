---
description: The interface for your own field pack, with solid obstacles and MJCF parts.
icon: puzzle-piece
---

# SeasonFieldProvider

Describes the field of one game. [How do I add a new season field?](../documentation/how-to/kickoff-field-pack.md) builds one step by step.

**Package:** `yaps.spi`

YAPS finds field packs with Java's `ServiceLoader`. Register yours in the file `META-INF/services/yaps.spi.SeasonFieldProvider`, or pass an object to `SimWorldConfig.withSeasonField(...)`.

## Methods to implement

* **`seasonIdentifier()`** (`String`): Name for `withSeasonField(String)`.
* **`manifest()`** (`SeasonFieldManifest`): Size, carpet and obstacles.
* **`mjcfFieldFragment()`** (`String`): More parts as MJCF elements, or an empty string. Leave out `<mujoco>` and `<worldbody>`. Angles are in degrees. A `<body>` with a joint can move. [`getFieldParts()`](sim-world.md) returns where it is. [`FieldPartMjcf`](field-part-mjcf.md) writes bars, boxes and hinged parts for you.
* **`hasSolidWalls()`** (`boolean`): Whether the world puts a solid wall along each side. `true` by default. Return `false` if the pack has walls of its own.

## ArenaFieldProvider

**Package:** `yaps.core.field`

Extends `SeasonFieldProvider` for fields with parts that bend or score.

* **`arenaField()`** ([`ArenaFieldConfig`](arena-field-config.md)): Bending walls, ramps, funnels and nets.
* **`gamePieceRadius()`** (`Optional<Distance>`) and **`gamePieceMass()`** (`Optional<Mass>`): The game piece. Empty by default.

## SeasonFieldManifest

* **`seasonIdentifier()`** and **`displayName()`**: Short name and full name.
* **`fieldLengthMeters()`** and **`fieldWidthMeters()`**: Size.
* **`carpetFrictionCoefficient()`**: Friction of the carpet.
* **`obstacles()`** (`List<FieldObstacle>`): Solid boxes.
* **`aprilTagCount()`** and **`collisionAssetDigest()`**: Information for your own code. They do not change the simulation. The digest may be any text, but not empty.

## FieldObstacle

**Package:** `yaps.spi.SeasonFieldManifest`

* **`FieldObstacle.standingOnCarpet(String name, double centerXMeters, double centerYMeters, double halfExtentXMeters, double halfExtentYMeters, double heightMeters)`**: A box on the floor. A half extent is half the size of the box in that direction.
* **`new FieldObstacle(name, centerX, centerY, centerZ, halfExtentX, halfExtentY, halfExtentZ)`**: A box at any height, in meters.

MuJoCo gets positions and sizes rounded to `1 mm`.

## Installed packs

* **`"rebuilt"`**: The 2026 field. See [`RebuiltField`](arena-field-config.md#rebuiltfield). For Towers with rungs, see [`ClimbDetail`](arena-field-config.md#climbdetail).
* **`"standard-frc-arena"`**: The default. Open carpet, `16.54 m` by `8.21 m`, with four rigid walls. Its manifest also lists two pillars. Worlds leave them out, so that older simulations keep their results.

`SeasonFieldRegistry` in `yaps.core.field` lists them. Call `SeasonFieldRegistry.discover()`, then `availableIdentifiers()` or `findByIdentifier(String)`.

## Example

```java
public final class PostField implements SeasonFieldProvider {
  @Override
  public String seasonIdentifier() {
    return "post";
  }

  @Override
  public SeasonFieldManifest manifest() {
    return new SeasonFieldManifest(
        "post", "One post", 16.54, 8.21, 1.1, 0, "measured-by-hand",
        List.of(FieldObstacle.standingOnCarpet("post", 8.27, 4.1, 0.25, 0.25, 1.2)));
  }

  @Override
  public String mjcfFieldFragment() {
    return "";
  }
}
```
