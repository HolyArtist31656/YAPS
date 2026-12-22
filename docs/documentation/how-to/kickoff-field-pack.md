# Bake a season field pack in 48 hours

Use `tools/field-baker` and the `SeasonFieldProvider` interface to package a new competition field.

{% hint style="warning" %}
**A field pack sets the field size and carpet friction only.** `YapsWorld` reads the length, width and carpet friction from your `SeasonFieldManifest`. It does not load the obstacles, the MJCF fragment or the `.colbin` file yet, so obstacles from a pack never appear in the simulation.

To add obstacles today, pass `YapsWorld.ArenaObstacle` boxes to [`YapsWorld.createArena(...)`](../../api-reference/runtime-and-adapters.md#arena-game-pieces-and-compliant-field-queries).
{% endhint %}

{% stepper %}
{% step %}
### Write the season field spec JSON

Start from `examples/custom-season-field/arena-spec.json`. Enter the official field length, width, carpet friction, AprilTag count, and static obstacle boxes in Blue-origin NWU meters.

**Check it:** Every obstacle has positive finite `half_x`, `half_y`, and `half_z` values.
{% endstep %}

{% step %}
### Bake the deterministic collision binary and manifest

Run the Python CLI from the repository root.

```sh
PYTHONPATH=tools/field-baker python3 -m field_baker.cli \
  --spec examples/custom-season-field/arena-spec.json \
  --out build/season-field-pack
```

**Check it:** `build/season-field-pack` contains `collision.colbin` and `field-manifest.json`, and running the command twice prints the exact same `colbin_sha256`.
{% endstep %}

{% step %}
### Register your SeasonFieldProvider

Implement `yaps.spi.SeasonFieldProvider` and put its full class name in `META-INF/services/yaps.spi.SeasonFieldProvider`.

**Check it:** `SeasonFieldRegistry.discover().availableIdentifiers()` includes your season identifier. After you select it with `.withSeasonField("your-identifier")`, `world.fieldManifest().fieldLengthMeters()` returns your field length.
{% endstep %}
{% endstepper %}
