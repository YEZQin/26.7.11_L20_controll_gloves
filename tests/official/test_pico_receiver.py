import socket

import pytest

from l20_official.pico_protocol import PICO_DISCOVER, PICO_READY, PicoHandFrame, encode_pico_packet
from l20_official.pico_receiver import PicoUdpReceiver


def make_packet(sequence: int = 7) -> bytes:
    positions = tuple((float(index), 0.0, 0.0) for index in range(26))
    frame = PicoHandFrame(
        sequence=sequence,
        hand="left",
        tracked=True,
        source_time_us=123,
        joint_mask=(1 << 26) - 1,
        positions=positions,
        received_at=0.0,
        source=("127.0.0.1", 12345),
    )
    return encode_pico_packet(frame)


def test_receiver_returns_decoded_binary_pose_and_reports_bound_address() -> None:
    with PicoUdpReceiver("127.0.0.1", 0) as receiver:
        assert receiver.address[0] == "127.0.0.1"
        assert receiver.address[1] > 0
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(make_packet(sequence=19), receiver.address)
            sender_port = sender.getsockname()[1]
            frame = receiver.receive_once(timeout=1.0)

    assert frame is not None
    assert frame.sequence == 19
    assert frame.hand == "left"
    assert frame.source == ("127.0.0.1", sender_port)
    assert frame.received_at > 0.0


def test_receiver_uses_socket_timeout_and_nonblocking_mode() -> None:
    with PicoUdpReceiver("127.0.0.1", 0) as receiver:
        with pytest.raises(BlockingIOError):
            receiver.receive_once(timeout=0.0)
        with pytest.raises(socket.timeout):
            receiver.receive_once(timeout=0.01)


def test_receiver_replies_to_discovery_without_returning_a_frame() -> None:
    with PicoUdpReceiver("127.0.0.1", 0) as receiver:
        address = receiver.address
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.settimeout(1.0)
            sender.sendto(PICO_DISCOVER, address)

            assert receiver.receive_once(timeout=1.0) is None
            reply, source = sender.recvfrom(128)

    assert reply == PICO_READY
    assert source == address


def test_receiver_ignores_unrelated_ascii_but_propagates_malformed_pico_packets() -> None:
    with PicoUdpReceiver("127.0.0.1", 0) as receiver:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(b"not a PICO packet", receiver.address)
            assert receiver.receive_once(timeout=1.0) is None

            sender.sendto(b"L20PICO\x00", receiver.address)
            with pytest.raises(ValueError, match="length"):
                receiver.receive_once(timeout=1.0)


def test_close_is_idempotent() -> None:
    receiver = PicoUdpReceiver("127.0.0.1", 0)

    receiver.close()
    receiver.close()


def test_bind_errors_propagate() -> None:
    with PicoUdpReceiver("127.0.0.1", 0) as first:
        with pytest.raises(OSError):
            PicoUdpReceiver("127.0.0.1", first.address[1])
