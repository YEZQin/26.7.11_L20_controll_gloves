"""Simulation backend and deliberately disabled hardware boundary."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol

from .model import UrdfModel, validate_l20_model
from .paths import urdf_path


class BackendUnavailableError(RuntimeError):
    """Raised when PyBullet is not installed for the active interpreter."""


@dataclass(frozen=True, slots=True)
class BackendState:
    positions: dict[str, float]
    velocities: dict[str, float]
    contacts: list[dict[str, float | int]]
    simulation_time: float

    @property
    def collision_count(self) -> int:
        return len(self.contacts)


class HandBackend(Protocol):
    def load(self) -> None: ...
    def command(self, q21: dict[str, float]) -> None: ...
    def step(self) -> None: ...
    def get_state(self) -> BackendState: ...
    def hold(self) -> None: ...
    def shutdown(self) -> None: ...


class PyBulletBackend:
    backend_name = "pybullet"

    def __init__(
        self,
        hand: str,
        *,
        gui: bool = False,
        time_step: float = 1.0 / 240.0,
        force: float = 10.0,
        position_gain: float = 0.2,
        velocity_gain: float = 0.8,
    ) -> None:
        if hand not in {"left", "right"}:
            raise ValueError(f"hand must be left or right, got {hand!r}")
        configuration = (time_step, force, position_gain, velocity_gain)
        if not all(math.isfinite(float(value)) for value in configuration):
            raise ValueError("controller configuration values must be finite")
        if time_step <= 0 or force <= 0 or not 0 <= position_gain <= 1 or not 0 <= velocity_gain <= 1:
            raise ValueError("controller configuration must be finite, with positive timing/force and gains in 0..1")
        self.hand = hand
        self.gui = gui
        self.time_step = float(time_step)
        self.force = float(force)
        self.position_gain = float(position_gain)
        self.velocity_gain = float(velocity_gain)
        self.client_id: int | None = None
        self.body_id: int | None = None
        self.model: UrdfModel | None = None
        self.joint_name_to_index: dict[str, int] = {}
        self._simulation_time = 0.0
        self._p = None
        self._status_debug_id = -1

    def _module(self):
        if self._p is None:
            try:
                import pybullet
            except ImportError as exc:
                raise BackendUnavailableError(
                    "PyBullet is not installed. Use Python 3.10+ and run: pip install pybullet==3.2.7"
                ) from exc
            self._p = pybullet
        return self._p

    def load(self) -> None:
        if self.client_id is not None:
            return
        p = self._module()
        model = validate_l20_model(urdf_path(self.hand))
        client_id = p.connect(p.GUI if self.gui else p.DIRECT)
        if client_id < 0:
            raise BackendUnavailableError("PyBullet could not create a GUI/DIRECT connection")
        self.client_id = client_id
        self.model = model
        try:
            p.setTimeStep(self.time_step, physicsClientId=client_id)
            p.setGravity(0.0, 0.0, 0.0, physicsClientId=client_id)
            flags = p.URDF_USE_INERTIA_FROM_FILE | p.URDF_USE_SELF_COLLISION
            self.body_id = p.loadURDF(
                str(model.path),
                basePosition=(0.0, 0.0, 0.0),
                baseOrientation=p.getQuaternionFromEuler((0.0, 0.0, 0.0)),
                useFixedBase=True,
                flags=flags,
                physicsClientId=client_id,
            )
            for index in range(p.getNumJoints(self.body_id, physicsClientId=client_id)):
                info = p.getJointInfo(self.body_id, index, physicsClientId=client_id)
                name = info[1].decode("utf-8")
                self.joint_name_to_index[name] = index
            missing = set(model.joints) - set(self.joint_name_to_index)
            if missing:
                raise RuntimeError("PyBullet did not load joints: " + ", ".join(sorted(missing)))
            if self.gui:
                p.resetDebugVisualizerCamera(
                    cameraDistance=0.45,
                    cameraYaw=45,
                    cameraPitch=-25,
                    cameraTargetPosition=(0.0, 0.0, 0.08),
                    physicsClientId=client_id,
                )
        except Exception:
            self.shutdown()
            raise

    def command(self, q21: dict[str, float]) -> None:
        if self.client_id is None or self.body_id is None or self.model is None:
            raise RuntimeError("backend is not loaded")
        missing = set(self.model.revolute) - set(q21)
        if missing:
            raise ValueError("joint command is missing: " + ", ".join(sorted(missing)))
        p = self._module()
        for name, joint in self.model.revolute.items():
            target = float(q21[name])
            if not math.isfinite(target):
                raise ValueError(f"joint {name} target must be finite")
            effort = self.force if joint.effort is None else min(self.force, joint.effort)
            p.setJointMotorControl2(
                self.body_id,
                self.joint_name_to_index[name],
                p.POSITION_CONTROL,
                targetPosition=target,
                force=effort,
                positionGain=self.position_gain,
                velocityGain=self.velocity_gain,
                physicsClientId=self.client_id,
            )

    def step(self) -> None:
        if self.client_id is None:
            raise RuntimeError("backend is not loaded")
        self._module().stepSimulation(physicsClientId=self.client_id)
        self._simulation_time += self.time_step

    def get_state(self) -> BackendState:
        if self.client_id is None or self.body_id is None or self.model is None:
            raise RuntimeError("backend is not loaded")
        p = self._module()
        positions: dict[str, float] = {}
        velocities: dict[str, float] = {}
        for name in self.model.revolute:
            state = p.getJointState(
                self.body_id, self.joint_name_to_index[name], physicsClientId=self.client_id
            )
            positions[name] = float(state[0])
            velocities[name] = float(state[1])
        contacts = [
            {
                "link_a": int(contact[3]),
                "link_b": int(contact[4]),
                "distance": float(contact[8]),
                "normal_force": float(contact[9]),
            }
            for contact in p.getContactPoints(
                bodyA=self.body_id, bodyB=self.body_id, physicsClientId=self.client_id
            )
        ]
        return BackendState(positions, velocities, contacts, self._simulation_time)

    def hold(self) -> None:
        """Capture measured joint positions and use them as new motor targets."""
        if self.client_id is None or self.body_id is None or self.model is None:
            raise RuntimeError("backend is not loaded")
        positions = self.get_state().positions
        p = self._module()
        for name, joint in self.model.revolute.items():
            index = self.joint_name_to_index[name]
            p.resetJointState(
                self.body_id, index, targetValue=positions[name], targetVelocity=0.0,
                physicsClientId=self.client_id,
            )
            p.setJointMotorControl2(
                self.body_id, index, p.POSITION_CONTROL,
                targetPosition=positions[name],
                force=joint.effort or self.force,
                positionGain=max(0.5, self.position_gain),
                velocityGain=1.0,
                physicsClientId=self.client_id,
            )

    def set_status_text(self, text: str) -> None:
        if self.client_id is None or not self.gui:
            return
        p = self._module()
        self._status_debug_id = p.addUserDebugText(
            text,
            textPosition=(0.0, 0.0, 0.24),
            textColorRGB=(0.1, 0.9, 0.2) if "E-STOP" not in text else (1.0, 0.1, 0.1),
            textSize=1.2,
            lifeTime=0,
            replaceItemUniqueId=self._status_debug_id,
            physicsClientId=self.client_id,
        )

    def poll_keys(self) -> set[str]:
        if self.client_id is None or not self.gui:
            return set()
        p = self._module()
        events = p.getKeyboardEvents(physicsClientId=self.client_id)
        key_map = {
            ord(" "): "space",
            ord("."): ".",
            ord("l"): "l",
            ord("+"): "+",
            ord("="): "+",
            ord("-"): "-",
            ord("e"): "e",
            ord("q"): "q",
        }
        return {
            key_map[code]
            for code, state in events.items()
            if code in key_map and state & p.KEY_WAS_TRIGGERED
        }

    def shutdown(self) -> None:
        if self.client_id is not None:
            try:
                self._module().disconnect(physicsClientId=self.client_id)
            finally:
                self.client_id = None
                self.body_id = None
                self.joint_name_to_index.clear()
                self._status_debug_id = -1

    def __enter__(self) -> "PyBulletBackend":
        self.load()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.shutdown()


class DisabledHardwareBackend:
    """A safety boundary that cannot contact real hardware in this phase."""

    _MESSAGE = "hardware output is disabled in this simulation-only release"
    backend_name = "hardware-disabled"

    def load(self) -> None:
        raise NotImplementedError(self._MESSAGE)

    def command(self, q21: dict[str, float]) -> None:
        raise NotImplementedError(self._MESSAGE)

    def step(self) -> None:
        raise NotImplementedError(self._MESSAGE)

    def get_state(self) -> BackendState:
        raise NotImplementedError(self._MESSAGE)

    def hold(self) -> None:
        raise NotImplementedError(self._MESSAGE)

    def shutdown(self) -> None:
        return None
