"""Optional ROS2 adapters using the official LinkerHand SDK Topic contract."""

from __future__ import annotations

from dataclasses import dataclass
import importlib.util
from queue import Queue
import sys
import time
from typing import Any

from .frames import SourceFrame
from .protocol import OfficialCommand20
from .tactile import parse_sdk_tactile_json


def ros2_available() -> bool:
    if "rclpy" in sys.modules:
        return sys.modules["rclpy"] is not None
    try:
        return importlib.util.find_spec("rclpy") is not None
    except (ImportError, ValueError):
        return False


@dataclass(frozen=True, slots=True)
class Ros2TopicConfig:
    hand: str
    raw_command: str
    arc_command: str
    state: str
    matrix: str
    mass: str
    simulated_state: str

    @classmethod
    def for_hand(cls, hand: str) -> "Ros2TopicConfig":
        if hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        prefix = f"/cb_{hand}_hand"
        return cls(
            hand,
            f"{prefix}_control_cmd",
            f"{prefix}_control_cmd_arc",
            f"{prefix}_state",
            f"{prefix}_matrix_touch",
            f"{prefix}_matrix_touch_mass",
            f"{prefix}_state_sim",
        )


class Ros2InputBridge:
    """ROS2 input-only bridge; it intentionally has no hardware publisher."""

    def __init__(
        self,
        config: Ros2TopicConfig,
        *,
        command_queue: Any | None = None,
        tactile_queue: Any | None = None,
    ) -> None:
        self.config = config
        self.command_queue = command_queue or Queue(maxsize=1)
        self.tactile_queue = tactile_queue or Queue(maxsize=1)
        self.node: Any | None = None
        self.state_publisher: Any | None = None
        self._sequence = 0

    def start(self) -> None:
        try:
            import rclpy
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
        except (ImportError, ModuleNotFoundError) as exc:
            raise RuntimeError("ROS2 bridge requires rclpy, sensor_msgs and std_msgs") from exc
        rclpy.init(args=None)
        self.node = rclpy.create_node("l20_official_sim_bridge")
        self.node.create_subscription(JointState, self.config.raw_command, self._on_raw, 10)
        self.node.create_subscription(String, self.config.matrix, self._on_matrix, 10)
        self.node.create_subscription(String, self.config.mass, self._on_mass, 10)
        self.state_publisher = self.node.create_publisher(JointState, self.config.simulated_state, 10)

    def _on_raw(self, message: Any) -> None:
        command = OfficialCommand20.from_values(message.position)
        self._sequence += 1
        self.command_queue.put(
            SourceFrame(time.monotonic(), self._sequence, "ros2", self.config.hand, command)
        )

    def _on_matrix(self, message: Any) -> None:
        self.tactile_queue.put(
            parse_sdk_tactile_json(message.data, self.config.hand, time.monotonic())
        )

    def _on_mass(self, _message: Any) -> None:
        # The matrix callback computes exact per-finger mass; the SDK mass Topic
        # remains subscribed for diagnostics and future schema reconciliation.
        return None

    def publish_state(self, positions: dict[str, float]) -> None:
        if self.node is None or self.state_publisher is None:
            raise RuntimeError("ROS2 bridge is not started")
        from sensor_msgs.msg import JointState

        message = JointState()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = list(positions)
        message.position = [float(positions[name]) for name in message.name]
        self.state_publisher.publish(message)

    def close(self) -> None:
        if self.node is not None:
            self.node.destroy_node()
            self.node = None

