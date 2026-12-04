# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Determinism and schema unit tests for the YAPS field-baker CLI."""

from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

from field_baker.baker import bake_field_pack
from field_baker.manifest import COLBIN_MAGIC, FieldBakeInput, FieldObstacleSpec


class FieldBakerDeterminismTest(unittest.TestCase):
    """Verifies bit-exact reproducibility across repeated field-baker invocations."""

    def test_repeated_bake_produces_identical_sha256_digests(self) -> None:
        spec = FieldBakeInput(
            season_identifier="standard-frc-arena",
            display_name="Standard FRC Competition Arena",
            field_length_meters=16.54,
            field_width_meters=8.21,
            carpet_friction=1.10,
            april_tag_count=16,
            obstacles=[
                FieldObstacleSpec("red_pillar", 11.64, 4.105, 0.60, 0.25, 0.25, 0.60),
                FieldObstacleSpec("blue_pillar", 4.90, 4.105, 0.60, 0.25, 0.25, 0.60),
            ],
        )
        with tempfile.TemporaryDirectory() as tmp:
            first = bake_field_pack(spec, Path(tmp) / "run_a")
            second = bake_field_pack(spec, Path(tmp) / "run_b")
            self.assertEqual(first["colbin_sha256"], second["colbin_sha256"])
            self.assertEqual(first["manifest_sha256"], second["manifest_sha256"])

            colbin = (Path(tmp) / "run_a" / "collision.colbin").read_bytes()
            self.assertTrue(colbin.startswith(COLBIN_MAGIC))

            manifest = json.loads((Path(tmp) / "run_a" / "field-manifest.json").read_text())
            self.assertEqual(manifest["collisionAssetDigest"], first["colbin_sha256"])
            self.assertEqual(manifest["obstacles"][0]["name"], "blue_pillar")


if __name__ == "__main__":
    unittest.main()
