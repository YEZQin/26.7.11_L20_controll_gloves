"""URDF inspection and L20 topology validation."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET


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
    for name, mimic in model.mimics.items():
        if mimic.source not in model.revolute:
            errors.append(f"mimic joint {name} references missing revolute joint {mimic.source}")
    if model.missing_meshes:
        errors.append("missing meshes: " + ", ".join(str(path) for path in model.missing_meshes))
    if errors:
        raise ModelValidationError(f"invalid L20 model {model.path}: " + "; ".join(errors))
    return model

