"""Stable MuJoCo backend for the official LinkerHand L20 MJCF assets."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from .backend import BackendState, BackendUnavailableError
from .mjcf import validate_l20_mjcf
from .model import UrdfModel, validate_l20_model
from .paths import mjcf_path, urdf_path


class MujocoBackend:
    backend_name = "mujoco"

    def __init__(
        self,
        hand: str,
        *,
        gui: bool = False,
        position_kp: float = 10.0,
        joint_damping: float = 0.8,
    ) -> None:
        if hand not in {"left", "right"}:
            raise ValueError(f"hand must be left or right, got {hand!r}")
        if not math.isfinite(position_kp) or position_kp <= 0.0:
            raise ValueError("position_kp must be a finite positive value")
        if not math.isfinite(joint_damping) or joint_damping <= 0.0:
            raise ValueError("joint_damping must be a finite positive value")
        self.hand = hand
        self.gui = bool(gui)
        self.position_kp = float(position_kp)
        self.joint_damping = float(joint_damping)
        self.time_step = 0.002
        self.model_spec: UrdfModel | None = None
        self.model: Any | None = None
        self.data: Any | None = None
        self.viewer: Any | None = None
        self.joint_ids: dict[str, int] = {}
        self.qpos_addresses: dict[str, int] = {}
        self.dof_addresses: dict[str, int] = {}
        self.actuator_by_joint: dict[str, int] = {}
        self.control_limits: dict[str, tuple[float, float]] = {}
        self.base_collision_geom_ids: list[int] = []
        self._target: dict[str, float] = {}
        self._keys: set[str] = set()
        self._viewer_closed = False
        self._mujoco = None

    def _module(self):
        if self._mujoco is None:
            try:
                import mujoco
            except ImportError as exc:
                raise BackendUnavailableError(
                    "MuJoCo is not installed. Run: pip install mujoco==3.10.0"
                ) from exc
            self._mujoco = mujoco
        return self._mujoco

    @staticmethod
    def _mesh_assets(xml_path: Path) -> dict[str, bytes]:
        return {
            path.name: path.read_bytes()
            for path in sorted((xml_path.parent / "meshes").glob("*.STL"))
        }

    def load(self) -> None:
        if self.model is not None:
            return
        mujoco = self._module()
        xml_path = mjcf_path(self.hand)
        self.model_spec = validate_l20_model(urdf_path(self.hand))
        validate_l20_mjcf(xml_path, self.model_spec)
        try:
            self.model = mujoco.MjModel.from_xml_string(
                xml_path.read_text(encoding="utf-8"),
                assets=self._mesh_assets(xml_path),
            )
            self.model.dof_damping[:] = self.joint_damping
            self.model.actuator_gainprm[:, 0] = self.position_kp
            self.model.actuator_biasprm[:, 1] = -self.position_kp
            self.model.jnt_solref[:, 0] = 0.002
            self.data = mujoco.MjData(self.model)
            self.time_step = float(self.model.opt.timestep)
            for geom_id in range(int(self.model.ngeom)):
                mesh_id = int(self.model.geom_dataid[geom_id])
                if mesh_id < 0:
                    continue
                mesh_name = mujoco.mj_id2name(
                    self.model, mujoco.mjtObj.mjOBJ_MESH, mesh_id
                )
                if mesh_name == "base_link":
                    self.base_collision_geom_ids.append(geom_id)
                    self.model.geom_contype[geom_id] = 0
                    self.model.geom_conaffinity[geom_id] = 0
            if len(self.base_collision_geom_ids) != 1:
                raise RuntimeError(
                    "MuJoCo L20 model must contain exactly one base_link collision geometry"
                )
            for name, joint in self.model_spec.revolute.items():
                joint_id = int(
                    mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
                )
                if joint_id < 0:
                    raise RuntimeError(f"MuJoCo model is missing joint {name}")
                self.joint_ids[name] = joint_id
                self.qpos_addresses[name] = int(self.model.jnt_qposadr[joint_id])
                self.dof_addresses[name] = int(self.model.jnt_dofadr[joint_id])
                assert joint.lower is not None and joint.upper is not None
                initial = min(joint.upper, max(joint.lower, 0.0))
                self.data.qpos[self.qpos_addresses[name]] = initial

            for actuator_id in range(int(self.model.nu)):
                joint_id = int(self.model.actuator_trnid[actuator_id, 0])
                name = mujoco.mj_id2name(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_id
                )
                if name is None or name in self.actuator_by_joint:
                    raise RuntimeError("MuJoCo position actuators must map uniquely to named joints")
                self.actuator_by_joint[name] = actuator_id
            missing = set(self.model_spec.revolute) - set(self.actuator_by_joint)
            extra = set(self.actuator_by_joint) - set(self.model_spec.revolute)
            if missing or extra:
                raise RuntimeError(
                    f"MuJoCo actuator mismatch; missing={sorted(missing)}, extra={sorted(extra)}"
                )

            for name, actuator_id in self.actuator_by_joint.items():
                joint = self.model_spec.revolute[name]
                assert joint.lower is not None and joint.upper is not None
                actuator_lower, actuator_upper = (
                    float(value) for value in self.model.actuator_ctrlrange[actuator_id]
                )
                lower = max(joint.lower, actuator_lower)
                upper = min(joint.upper, actuator_upper)
                if lower >= upper:
                    raise RuntimeError(f"empty URDF/MJCF control range for joint {name}")
                self.control_limits[name] = (lower, upper)
                self.data.ctrl[actuator_id] = self.data.qpos[self.qpos_addresses[name]]
            self._target = self.get_state().positions
            mujoco.mj_forward(self.model, self.data)
            if self.gui:
                import mujoco.viewer

                self.viewer = mujoco.viewer.launch_passive(
                    self.model, self.data, key_callback=self.key_callback
                )
        except Exception:
            self.shutdown()
            raise

    def _require_loaded(self) -> tuple[Any, Any, UrdfModel]:
        if self.model is None or self.data is None or self.model_spec is None:
            raise RuntimeError("backend is not loaded")
        return self.model, self.data, self.model_spec

    def command(self, q21: dict[str, float]) -> None:
        _, data, model_spec = self._require_loaded()
        missing = set(model_spec.revolute) - set(q21)
        extra = set(q21) - set(model_spec.revolute)
        if missing or extra:
            raise ValueError(
                f"joint command mismatch; missing={sorted(missing)}, extra={sorted(extra)}"
            )
        targets: dict[str, float] = {}
        for name, actuator_id in self.actuator_by_joint.items():
            target = float(q21[name])
            if not math.isfinite(target):
                raise ValueError(f"joint {name} target must be finite")
            lower, upper = self.control_limits[name]
            target = min(upper, max(lower, target))
            data.ctrl[actuator_id] = target
            targets[name] = target
        self._target = targets

    def step(self) -> None:
        model, data, _ = self._require_loaded()
        self._module().mj_step(model, data)
        if self.viewer is not None:
            if self.viewer.is_running():
                self.viewer.sync()
            else:
                self._viewer_closed = True

    def get_state(self) -> BackendState:
        model, data, model_spec = self._require_loaded()
        positions = {
            name: float(data.qpos[self.qpos_addresses[name]])
            for name in model_spec.revolute
        }
        velocities = {
            name: float(data.qvel[self.dof_addresses[name]])
            for name in model_spec.revolute
        }
        contacts: list[dict[str, float | int]] = []
        if int(data.ncon):
            import numpy as np

            force = np.zeros(6, dtype=float)
            for index in range(int(data.ncon)):
                contact = data.contact[index]
                self._module().mj_contactForce(model, data, index, force)
                contacts.append(
                    {
                        "link_a": int(contact.geom1),
                        "link_b": int(contact.geom2),
                        "distance": float(contact.dist),
                        "normal_force": float(force[0]),
                    }
                )
        return BackendState(positions, velocities, contacts, float(data.time))

    def hold(self) -> None:
        model, data, _ = self._require_loaded()
        positions = self.get_state().positions
        data.qvel[:] = 0.0
        for name, actuator_id in self.actuator_by_joint.items():
            data.ctrl[actuator_id] = positions[name]
        self._target = positions
        self._module().mj_forward(model, data)

    def key_callback(self, key: int) -> None:
        key_map = {
            ord(" "): "space",
            ord("."): ".",
            ord("L"): "l",
            ord("l"): "l",
            ord("+"): "+",
            ord("="): "+",
            ord("-"): "-",
            ord("E"): "e",
            ord("e"): "e",
            ord("Q"): "q",
            ord("q"): "q",
        }
        if key in key_map:
            self._keys.add(key_map[key])

    def poll_keys(self) -> set[str]:
        keys = set(self._keys)
        self._keys.clear()
        if self._viewer_closed:
            keys.add("q")
            self._viewer_closed = False
        return keys

    def set_status_text(self, text: str) -> None:
        return None

    def shutdown(self) -> None:
        if self.viewer is not None:
            try:
                self.viewer.close()
            finally:
                self.viewer = None
        self.model = None
        self.data = None
        self.model_spec = None
        self.joint_ids.clear()
        self.qpos_addresses.clear()
        self.dof_addresses.clear()
        self.actuator_by_joint.clear()
        self.control_limits.clear()
        self.base_collision_geom_ids.clear()
        self._target.clear()
        self._keys.clear()
        self._viewer_closed = False

    def __enter__(self) -> "MujocoBackend":
        self.load()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.shutdown()
