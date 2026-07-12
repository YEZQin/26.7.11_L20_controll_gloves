from __future__ import annotations

import json
from pathlib import Path
import socket

import pytest

from l20_official.glove import (
    GloveCalibration,
    GloveReplay,
    GloveRetargeter,
    UdpGloveReceiver,
    decode_glove_datagram,
)


def payload(*, sequence: int = 7) -> dict[str, object]:
    return {
        "timestamp": 1.25,
        "sequence": sequence,
        "hand": "right",
        "mode": "command20",
        "joints": list(range(20)),
        "palm_pose": [0, 0, 0, 0, 0, 0, 1],
    }


def test_command20_datagram_preserves_raw_frame() -> None:
    frame = decode_glove_datagram(json.dumps(payload()).encode())
    assert frame.raw_joints == tuple(float(i) for i in range(20))
    assert frame.palm_pose is not None
    assert frame.palm_pose.quaternion == (0.0, 0.0, 0.0, 1.0)
    assert GloveRetargeter().map(frame).values[11:15] == (255.0,) * 4


def test_named_joints_require_names_and_calibration() -> None:
    data = payload()
    data.update(mode="named_joints", joints=[0.2, 0.8])
    with pytest.raises(ValueError, match="joint_names"):
        decode_glove_datagram(json.dumps(data).encode())
    data["joint_names"] = ["index_flex", "middle_flex"]
    frame = decode_glove_datagram(json.dumps(data).encode())
    with pytest.raises(ValueError, match="calibration"):
        GloveRetargeter().map(frame)


def test_named_joint_calibration_maps_and_clamps() -> None:
    data = payload()
    data.update(mode="named_joints", joints=[-1.0, 2.0], joint_names=["index_flex", "middle_flex"])
    frame = decode_glove_datagram(json.dumps(data).encode())
    calibration = GloveCalibration.from_dict({
        "index_flex": {"open": 0.0, "closed": 1.0, "slot": 1},
        "middle_flex": {"open": 0.0, "closed": 1.0, "slot": 2},
    })
    command = GloveRetargeter(calibration).map(frame)
    assert command.values[1] == 0.0
    assert command.values[2] == 255.0


def test_udp_receiver_accepts_localhost_packet() -> None:
    with UdpGloveReceiver("127.0.0.1", 0) as receiver:
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender.sendto(json.dumps(payload()).encode(), receiver.address)
        received = receiver.receive_once(timeout=1.0)
        sender.close()
    assert received.sequence == 7


def test_sample_replay_is_deterministic() -> None:
    source = Path(__file__).parents[2] / "data" / "glove_sample.jsonl"
    first = [frame.raw_joints for frame in GloveReplay(source)]
    second = [frame.raw_joints for frame in GloveReplay(source)]
    assert first == second
    assert len(first) >= 3
