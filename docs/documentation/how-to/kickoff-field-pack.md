# Bake a season field pack in 48 hours

Use `tools/field-baker` and the `SeasonFieldProvider` SPI to ship a new FRC season field without modifying `yaps-core`.

{% stepper %}
{% step %}
### Write the season field spec JSON

Create a JSON spec with the official field length, width, carpet friction, AprilTag count, and static obstacle boxes. See `examples/custom-season-field/arena-spec.json` for a complete starting file.

**Check it:** Every obstacle has finite positive half-extents in Blue-origin NWU meters.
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

Implement `yaps.spi.SeasonFieldProvider` and list your class name in `META-INF/services/yaps.spi.SeasonFieldProvider`.

**Check it:** `SeasonFieldRegistry.discover().availableIdentifiers()` includes your season identifier.
{% endstep %}
{% endstepper %}
