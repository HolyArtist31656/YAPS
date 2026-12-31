---
description: Ready-made bars, boxes and hinged parts for the MJCF of your own field pack.
icon: shapes
---

# FieldPartMjcf

Writes common field parts as MJCF, the XML format of MuJoCo. Return the text from [`mjcfFieldFragment()`](season-field-provider.md) of your field pack, and join several parts with `+`. [How do I add a new season field?](../documentation/how-to/kickoff-field-pack.md#add-a-bar-a-chain-and-a-door) uses it step by step.

**Package:** `yaps.core.field`

Everything is in meters, kilograms and degrees, and is measured from the blue origin. Names have to be unique in the whole field. A wrong value gives an `IllegalArgumentException` with the name of the part.

## Parts that do not move

* **`bar(String name, Translation3d start, Translation3d end, double diameterMeters, FieldMaterialPreset material)`**: A round bar, pipe, rung, post or peg. Both ends are rounded, and reach half the diameter farther than `start` and `end`.
* **`box(String name, Translation3d center, double lengthXMeters, double widthYMeters, double heightZMeters, FieldMaterialPreset material)`**: An upright box. The sizes are whole lengths, not half ones as in `FieldObstacle`.

For something to hang from, use `FieldMaterialPreset.STEEL`. Its contact is stiff enough to hold a heavy robot.

## Parts that turn

* **`hinged(String name, Translation3d pivot, Translation3d axis, double minDegrees, double maxDegrees, double springNmPerRad, double dampingNmPerRadPerSec, String... shapes)`**: A door, a gate, a flap or a swinging bar.

The shapes are `bar(...)` and `box(...)` with a mass in kilograms before the material. Measure them from the pivot:

* **`bar(name, start, end, diameterMeters, massKg, material)`**
* **`box(name, center, lengthXMeters, widthYMeters, heightZMeters, massKg, material)`**

The part starts at 0 degrees, the way its shapes are drawn. The spring pulls it back there, and `0` means no spring. Because it starts at 0, `minDegrees` is 0 or less and `maxDegrees` is 0 or more. Positive angles turn counterclockwise when the axis points at you.

[`world.getFieldParts().getPose(name, origin)`](sim-world.md) returns where the part is.

## Example

```java
@Override
public String mjcfFieldFragment() {
  return FieldPartMjcf.bar(
          "low_rung",
          new Translation3d(6.5, 1.5, 0.686),
          new Translation3d(6.5, 2.7, 0.686),
          0.0422,
          FieldMaterialPreset.STEEL)
      + FieldPartMjcf.hinged(
          "door",
          new Translation3d(11, 5.5, 0.6), // the hinge
          new Translation3d(0, 0, 1), // straight up
          -90,
          90,
          10, // spring
          4, // damping
          FieldPartMjcf.box(
              "door_panel", new Translation3d(0, 0.5, 0), 0.04, 1, 1, 5, FieldMaterialPreset.HDPE));
}
```

Wheels have no grip on these parts. For a slope that robots drive on, use a [`FieldRamp`](arena-field-config.md#fieldramp).
