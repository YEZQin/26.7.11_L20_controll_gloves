"""Stable paths to repository-owned assets and data."""

from __future__ import annotations

import os
from pathlib import Path
import sys


def project_root() -> Path:
    override = os.environ.get("L20_SIM_RESOURCE_ROOT")
    if override:
        root = Path(override).expanduser().resolve()
        if not all((root / name).is_dir() for name in ("assets", "config", "data")):
            raise RuntimeError(
                f"L20_SIM_RESOURCE_ROOT must contain assets, config, and data directories: {root}"
            )
        return root
    checkout = Path(__file__).resolve().parents[2]
    if all((checkout / name).is_dir() for name in ("assets", "config", "data")):
        return checkout
    installed = Path(sys.prefix).resolve() / "share" / "l20_sim_platform"
    if all((installed / name).is_dir() for name in ("assets", "config", "data")):
        return installed
    raise RuntimeError(
        "L20 simulation resources were not found; reinstall the package or set L20_SIM_RESOURCE_ROOT"
    )


def asset_root() -> Path:
    return project_root() / "assets"


def data_root() -> Path:
    return project_root() / "data"


def urdf_path(hand: str) -> Path:
    if hand not in {"left", "right"}:
        raise ValueError(f"hand must be left or right, got {hand!r}")
    return asset_root() / "l20" / hand / f"linkerhand_l20_{hand}.urdf"


def mjcf_path(hand: str) -> Path:
    if hand not in {"left", "right"}:
        raise ValueError(f"hand must be left or right, got {hand!r}")
    return asset_root() / "l20" / hand / f"linkerhand_l20_{hand}.xml"
