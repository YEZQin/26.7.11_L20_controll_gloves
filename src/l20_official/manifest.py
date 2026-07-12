"""Pinned official repository facts and local asset validation."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
from typing import Any

from l20_sim.mjcf import validate_l20_mjcf
from l20_sim.model import validate_l20_model
from l20_sim.paths import mjcf_path, project_root, urdf_path


@dataclass(frozen=True, slots=True)
class ManifestReport:
    ok: bool
    hand: str
    revolute_count: int
    mimic_count: int
    mesh_count: int
    mapping_profile: str
    upstream_conflicts: tuple[str, ...]


class OfficialManifest:
    """Immutable view of the checked-in official-source manifest."""

    def __init__(self, data: dict[str, Any]) -> None:
        self._data = data
        self.sdk_commit = str(data["sdk"]["commit"])
        self.sim_commit = str(data["sim"]["commit"])
        self.mapping_profile = str(data["mapping_profile"])

    @classmethod
    def load(cls, path: Path | None = None) -> "OfficialManifest":
        source = path or project_root() / "config" / "official_l20_manifest.json"
        try:
            data = json.loads(Path(source).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(f"cannot load official L20 manifest {source}: {exc}") from exc
        if not isinstance(data, dict):
            raise ValueError("official L20 manifest root must be an object")
        return cls(data)

    @property
    def topics(self) -> dict[str, str]:
        return dict(self._data["topics"])

    @property
    def thumb_mapping(self) -> dict[int, str]:
        return {int(slot): str(name) for slot, name in self._data["thumb_mapping"].items()}

    def validate(self, hand: str) -> ManifestReport:
        if hand not in {"left", "right"}:
            raise ValueError(f"hand must be left or right, got {hand!r}")
        if self.mapping_profile != "sdk_urdf":
            raise ValueError("official mapping_profile must be sdk_urdf")
        paths = {"urdf": urdf_path(hand), "mjcf": mjcf_path(hand)}
        hashes = self._data["asset_sha256"]
        for kind, source in paths.items():
            actual = hashlib.sha256(source.read_bytes()).hexdigest()
            expected = str(hashes[f"{hand}_{kind}"])
            if actual != expected:
                raise ValueError(
                    f"official {hand} {kind} hash mismatch: expected {expected}, got {actual}"
                )
        urdf = validate_l20_model(paths["urdf"])
        mjcf = validate_l20_mjcf(paths["mjcf"], urdf)
        return ManifestReport(
            ok=True,
            hand=hand,
            revolute_count=len(urdf.revolute),
            mimic_count=len(urdf.mimics),
            mesh_count=mjcf.mesh_count,
            mapping_profile=self.mapping_profile,
            upstream_conflicts=("thumb slots 5/10 differ in legacy_sim",),
        )

