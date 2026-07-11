"""Stable paths to repository-owned assets and data."""

from __future__ import annotations

from pathlib import Path


def project_root() -> Path:
    return Path(__file__).resolve().parents[2]


def asset_root() -> Path:
    return project_root() / "assets"


def data_root() -> Path:
    return project_root() / "data"


def urdf_path(hand: str) -> Path:
    if hand not in {"left", "right"}:
        raise ValueError(f"hand must be left or right, got {hand!r}")
    return asset_root() / "l20" / hand / f"linkerhand_l20_{hand}.urdf"

