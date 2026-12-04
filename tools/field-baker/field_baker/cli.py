# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Command-line entry point for the YAPS field-baker CAD asset pipeline."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence

from .baker import bake_field_pack, load_spec_file


def main(argv: Sequence[str] | None = None) -> int:
    """Runs the field-baker CLI to emit deterministic collision and manifest files."""
    parser = argparse.ArgumentParser(
        prog="yaps-field-baker",
        description="Bake deterministic YAPS Season Field Package assets from a field spec.",
    )
    parser.add_argument("--spec", required=True, type=Path, help="Path to field spec JSON file.")
    parser.add_argument("--out", required=True, type=Path, help="Output directory for baked pack.")
    args = parser.parse_args(argv)

    spec = load_spec_file(args.spec)
    result = bake_field_pack(spec, args.out)
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
