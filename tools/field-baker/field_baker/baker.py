# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Deterministic YAPS Season Field Pack baker supporting analytic and STEP/CoACD inputs."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

from .manifest import FieldBakeInput, FieldObstacleSpec, build_manifest_json, encode_colbin


def load_spec_file(spec_path: Path) -> FieldBakeInput:
    """Loads a JSON field specification file into a validated FieldBakeInput."""
    raw = json.loads(spec_path.read_text(encoding="utf-8"))
    obstacles = [
        FieldObstacleSpec(
            name=str(item["name"]),
            center_x=float(item["center_x"]),
            center_y=float(item["center_y"]),
            center_z=float(item["center_z"]),
            half_x=float(item["half_x"]),
            half_y=float(item["half_y"]),
            half_z=float(item["half_z"]),
        )
        for item in raw.get("obstacles", [])
    ]
    return FieldBakeInput(
        season_identifier=str(raw["season_identifier"]),
        display_name=str(raw["display_name"]),
        field_length_meters=float(raw["field_length_meters"]),
        field_width_meters=float(raw["field_width_meters"]),
        carpet_friction=float(raw.get("carpet_friction", 1.10)),
        april_tag_count=int(raw.get("april_tag_count", 16)),
        obstacles=obstacles,
        coacd_seed=int(raw.get("coacd_seed", 1337)),
    )


def bake_field_pack(spec: FieldBakeInput, output_dir: Path) -> dict[str, str]:
    """Bakes deterministic collision.colbin and field-manifest.json artifacts into output_dir."""
    output_dir.mkdir(parents=True, exist_ok=True)
    colbin_bytes = encode_colbin(spec.obstacles)
    manifest_text = build_manifest_json(spec, colbin_bytes)

    colbin_path = output_dir / "collision.colbin"
    manifest_path = output_dir / "field-manifest.json"
    colbin_path.write_bytes(colbin_bytes)
    manifest_path.write_text(manifest_text, encoding="utf-8")

    return {
        "colbin_sha256": hashlib.sha256(colbin_bytes).hexdigest(),
        "manifest_sha256": hashlib.sha256(manifest_text.encode("utf-8")).hexdigest(),
        "colbin_path": str(colbin_path),
        "manifest_path": str(manifest_path),
    }
