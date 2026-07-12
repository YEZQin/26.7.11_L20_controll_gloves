"""Inspection and cross-validation for the official L20 MuJoCo models."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .model import ModelValidationError, UrdfModel


EXPECTED_MJCF_SHA256 = {
    "linker_hand_l20_left": "2b162f6d90ce92beda1773a5b177e0f59af6676d6834cb1cc282de9761707037",
    "linker_hand_l20_right": "96d783d833d529b512e1dcffac1e3259dcf9f65974f25a5eb3cd2e8199f5f653",
}


@dataclass(frozen=True, slots=True)
class MjcfModel:
    path: Path
    model_name: str
    joints: dict[str, tuple[float, float]]
    actuator_joints: tuple[str, ...]
    mesh_paths: tuple[Path, ...]

    @property
    def mesh_count(self) -> int:
        return len(self.mesh_paths)


def inspect_mjcf(path: Path) -> MjcfModel:
    path = Path(path).resolve()
    if not path.is_file():
        raise ModelValidationError(f"MJCF does not exist: {path}")
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError) as exc:
        raise ModelValidationError(f"cannot parse MJCF {path}: {exc}") from exc

    joints: dict[str, tuple[float, float]] = {}
    try:
        for element in root.findall(".//worldbody//joint"):
            name = element.attrib.get("name")
            if not name:
                continue
            if name in joints:
                raise ModelValidationError(f"duplicate MJCF joint name {name!r}")
            values = element.attrib.get("range", "").split()
            if len(values) != 2:
                raise ModelValidationError(f"MJCF joint {name} requires a two-value range")
            lower, upper = (float(value) for value in values)
            if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
                raise ModelValidationError(f"MJCF joint {name} has invalid limits")
            joints[name] = (lower, upper)
    except ValueError as exc:
        raise ModelValidationError(f"invalid numeric MJCF data in {path}: {exc}") from exc

    actuator_joints = tuple(
        element.attrib["joint"]
        for element in root.findall("./actuator/position")
        if "joint" in element.attrib
    )
    mesh_paths_list: list[Path] = []
    for element in root.findall("./asset/mesh"):
        filename = element.attrib.get("file")
        if not filename:
            continue
        direct = (path.parent / filename).resolve()
        packaged = (path.parent / "meshes" / filename).resolve()
        mesh_paths_list.append(direct if direct.is_file() else packaged)
    mesh_paths = tuple(mesh_paths_list)
    return MjcfModel(path, root.attrib.get("model", ""), joints, actuator_joints, mesh_paths)


def validate_l20_mjcf(path: Path, urdf: UrdfModel) -> MjcfModel:
    model = inspect_mjcf(path)
    errors: list[str] = []
    actual_hash = hashlib.sha256(model.path.read_bytes()).hexdigest()
    expected_hash = EXPECTED_MJCF_SHA256.get(model.model_name)
    if expected_hash is None or actual_hash != expected_hash:
        errors.append(
            "model does not match pinned official MJCF content "
            f"for {model.model_name!r} (sha256={actual_hash})"
        )
    if model.model_name != urdf.robot_name:
        errors.append(
            f"MJCF model name {model.model_name!r} differs from URDF {urdf.robot_name!r}"
        )
    if set(model.joints) != set(urdf.revolute):
        missing = sorted(set(urdf.revolute) - set(model.joints))
        extra = sorted(set(model.joints) - set(urdf.revolute))
        errors.append(f"MJCF revolute names differ from URDF; missing={missing}, extra={extra}")
    if len(model.actuator_joints) != len(set(model.actuator_joints)):
        errors.append("MJCF contains duplicate position actuator joints")
    if set(model.actuator_joints) != set(urdf.revolute):
        errors.append("MJCF actuator joints differ from URDF")
    for name in set(model.joints) & set(urdf.revolute):
        lower, upper = model.joints[name]
        source = urdf.revolute[name]
        if (
            source.lower is None
            or source.upper is None
            or not math.isclose(lower, source.lower, abs_tol=1e-6)
            or not math.isclose(upper, source.upper, abs_tol=1e-6)
        ):
            errors.append(f"joint limit mismatch for {name}")
    if model.mesh_count != 27:
        errors.append(f"expected 27 MJCF meshes, found {model.mesh_count}")
    missing_meshes = [mesh for mesh in model.mesh_paths if not mesh.is_file()]
    if missing_meshes:
        errors.append("missing MJCF meshes: " + ", ".join(str(path) for path in missing_meshes))
    if errors:
        raise ModelValidationError(f"invalid L20 MJCF {model.path}: " + "; ".join(errors))
    return model
