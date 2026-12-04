# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Data models and deterministic binary collision serialization for YAPS field packs."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import json
import struct
from typing import Sequence

COLBIN_MAGIC = b"YAPSCOL\x00"


@dataclass(frozen=True)
class FieldObstacleSpec:
    """Axis-aligned static field obstacle in Blue-origin NWU meters."""

    name: str
    center_x: float
    center_y: float
    center_z: float
    half_x: float
    half_y: float
    half_z: float


@dataclass(frozen=True)
class FieldBakeInput:
    """Declarative input specification for baking a deterministic YAPS season field pack."""

    season_identifier: str
    display_name: str
    field_length_meters: float
    field_width_meters: float
    carpet_friction: float
    april_tag_count: int
    obstacles: Sequence[FieldObstacleSpec]
    coacd_seed: int = 1337


def encode_colbin(obstacles: Sequence[FieldObstacleSpec]) -> bytes:
    """Encodes analytic field obstacles into a deterministic little-endian .colbin payload."""
    ordered = sorted(obstacles, key=lambda o: o.name)
    chunks = [COLBIN_MAGIC, struct.pack("<I", len(ordered))]
    for obs in ordered:
        name_bytes = obs.name.encode("utf-8")
        chunks.append(struct.pack("<H", len(name_bytes)))
        chunks.append(name_bytes)
        chunks.append(
            struct.pack(
                "<dddddd",
                obs.center_x,
                obs.center_y,
                obs.center_z,
                obs.half_x,
                obs.half_y,
                obs.half_z,
            )
        )
    return b"".join(chunks)


def build_manifest_json(spec: FieldBakeInput, colbin_bytes: bytes) -> str:
    """Builds a canonical, deterministically sorted field-manifest.json string."""
    digest = hashlib.sha256(colbin_bytes).hexdigest()
    ordered_obstacles = sorted(spec.obstacles, key=lambda o: o.name)
    payload = {
        "aprilTagCount": spec.april_tag_count,
        "carpetFrictionCoefficient": spec.carpet_friction,
        "coacdSeed": spec.coacd_seed,
        "collisionAssetDigest": digest,
        "displayName": spec.display_name,
        "fieldLengthMeters": spec.field_length_meters,
        "fieldWidthMeters": spec.field_width_meters,
        "obstacles": [asdict(obs) for obs in ordered_obstacles],
        "seasonIdentifier": spec.season_identifier,
    }
    return json.dumps(payload, indent=2, sort_keys=True) + "\n"
