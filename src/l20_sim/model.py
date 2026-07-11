"""URDF inspection and L20 topology validation."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .protocol import L20_Q16_NAMES

EXPECTED_MIMICS = {
    "thumb_joint4": "thumb_joint3",
    "index_joint3": "index_joint2",
    "middle_joint3": "middle_joint2",
    "ring_joint3": "ring_joint2",
    "little_joint3": "little_joint2",
}
EXPECTED_FIXED = {
    "thumb_joint5", "index_joint4", "middle_joint4", "ring_joint4", "little_joint4"
}
EXPECTED_JOINTS = set(L20_Q16_NAMES) | set(EXPECTED_MIMICS) | EXPECTED_FIXED
EXPECTED_URDF_SHA256 = {
    "linker_hand_l20_left": "46fbf79bb4980604745f0781163c3ed8fdf371b9de750c39735aee9b9e061463",
    "linker_hand_l20_right": "27e2eddb72a6bcd8c79ee703f4992dc063e69e22991412f9b8d75ef789896ba2",
}


class ModelValidationError(ValueError):
    """Raised when a model cannot safely represent an L20 hand."""


@dataclass(frozen=True, slots=True)
class MimicSpec:
    source: str
    multiplier: float = 1.0
    offset: float = 0.0


@dataclass(frozen=True, slots=True)
class JointSpec:
    name: str
    kind: str
    lower: float | None = None
    upper: float | None = None
    effort: float | None = None
    velocity: float | None = None
    mimic: MimicSpec | None = None


@dataclass(frozen=True, slots=True)
class UrdfModel:
    path: Path
    robot_name: str
    joints: dict[str, JointSpec]
    mesh_paths: tuple[Path, ...]

    @property
    def revolute(self) -> dict[str, JointSpec]:
        return {name: joint for name, joint in self.joints.items() if joint.kind == "revolute"}

    @property
    def fixed(self) -> dict[str, JointSpec]:
        return {name: joint for name, joint in self.joints.items() if joint.kind == "fixed"}

    @property
    def mimics(self) -> dict[str, MimicSpec]:
        return {
            name: joint.mimic
            for name, joint in self.revolute.items()
            if joint.mimic is not None
        }

    @property
    def independent_revolute(self) -> dict[str, JointSpec]:
        return {name: joint for name, joint in self.revolute.items() if joint.mimic is None}

    @property
    def missing_meshes(self) -> tuple[Path, ...]:
        return tuple(path for path in self.mesh_paths if not path.is_file())


def _optional_float(element: ET.Element | None, attribute: str) -> float | None:
    if element is None or attribute not in element.attrib:
        return None
    return float(element.attrib[attribute])


def _mesh_path(urdf_path: Path, filename: str) -> Path:
    if filename.startswith("file://"):
        filename = filename[7:]
    if filename.startswith("package://"):
        raise ModelValidationError(f"package mesh URI is not offline-relative: {filename}")
    candidate = Path(filename)
    return candidate if candidate.is_absolute() else urdf_path.parent / candidate


def inspect_urdf(path: Path) -> UrdfModel:
    path = Path(path).resolve()
    if not path.is_file():
        raise ModelValidationError(f"URDF does not exist: {path}")
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError) as exc:
        raise ModelValidationError(f"cannot parse URDF {path}: {exc}") from exc

    joints: dict[str, JointSpec] = {}
    for element in root.findall("joint"):
        name = element.attrib.get("name", "")
        kind = element.attrib.get("type", "")
        if not name or name in joints:
            raise ModelValidationError(f"invalid or duplicate joint name {name!r} in {path}")
        limit = element.find("limit")
        mimic_element = element.find("mimic")
        mimic = None
        try:
            if mimic_element is not None:
                source = mimic_element.attrib.get("joint", "")
                mimic = MimicSpec(
                    source=source,
                    multiplier=float(mimic_element.attrib.get("multiplier", "1")),
                    offset=float(mimic_element.attrib.get("offset", "0")),
                )
            joints[name] = JointSpec(
                name=name,
                kind=kind,
                lower=_optional_float(limit, "lower"),
                upper=_optional_float(limit, "upper"),
                effort=_optional_float(limit, "effort"),
                velocity=_optional_float(limit, "velocity"),
                mimic=mimic,
            )
        except ValueError as exc:
            raise ModelValidationError(
                f"joint {name} contains invalid numeric URDF data: {exc}"
            ) from exc

    mesh_paths: list[Path] = []
    for mesh in root.findall(".//mesh"):
        filename = mesh.attrib.get("filename")
        if filename:
            resolved = _mesh_path(path, filename).resolve()
            if resolved not in mesh_paths:
                mesh_paths.append(resolved)
    return UrdfModel(path, root.attrib.get("name", ""), joints, tuple(mesh_paths))


def validate_l20_model(path: Path) -> UrdfModel:
    model = inspect_urdf(path)
    errors: list[str] = []
    actual_hash = hashlib.sha256(model.path.read_bytes()).hexdigest()
    expected_hash = EXPECTED_URDF_SHA256.get(model.robot_name)
    if expected_hash is None or actual_hash != expected_hash:
        errors.append(
            "model does not match pinned official URDF content "
            f"for {model.robot_name!r} (sha256={actual_hash})"
        )
    expected = {
        "joints": (len(model.joints), 26),
        "revolute joints": (len(model.revolute), 21),
        "fixed joints": (len(model.fixed), 5),
        "mimic joints": (len(model.mimics), 5),
        "independent revolute joints": (len(model.independent_revolute), 16),
    }
    for label, (actual, wanted) in expected.items():
        if actual != wanted:
            errors.append(f"expected {wanted} {label}, found {actual}")
    if set(model.joints) != EXPECTED_JOINTS:
        missing = sorted(EXPECTED_JOINTS - set(model.joints))
        extra = sorted(set(model.joints) - EXPECTED_JOINTS)
        errors.append(f"unexpected L20 joint names; missing={missing}, extra={extra}")
    if set(model.independent_revolute) != set(L20_Q16_NAMES):
        errors.append("independent L20 joint names do not match the 16-slot schema")
    for name, joint in model.revolute.items():
        if (
            joint.lower is None or joint.upper is None
            or not math.isfinite(joint.lower) or not math.isfinite(joint.upper)
            or joint.lower >= joint.upper
        ):
            errors.append(f"finite ordered limits required for joint {name}")
        for label, value in (("effort", joint.effort), ("velocity", joint.velocity)):
            if value is None or not math.isfinite(value) or value <= 0:
                errors.append(f"finite positive {label} required for joint {name}")
    for name, mimic in model.mimics.items():
        if mimic.source not in model.revolute:
            errors.append(f"mimic joint {name} references missing revolute joint {mimic.source}")
        if not math.isfinite(mimic.multiplier) or not math.isfinite(mimic.offset):
            errors.append(f"mimic joint {name} has non-finite multiplier or offset")
    actual_mimics = {name: mimic.source for name, mimic in model.mimics.items()}
    if actual_mimics != EXPECTED_MIMICS:
        errors.append(f"unexpected L20 mimic topology: {actual_mimics}")
    if model.missing_meshes:
        errors.append("missing meshes: " + ", ".join(str(path) for path in model.missing_meshes))
    if errors:
        raise ModelValidationError(f"invalid L20 model {model.path}: " + "; ".join(errors))
    return model
