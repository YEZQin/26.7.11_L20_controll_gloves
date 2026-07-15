import socket
from types import SimpleNamespace

import pytest

from l20_official.springvr_protocol import decode_springvr_datagram, hand_bone_indices
from l20_official.springvr_receiver import SpringVrUdpReceiver, configure_udp_exclusivity

from .springvr_packets import make_springvr_packet


def test_decoder_reads_documented_1093_byte_layout() -> None:
    frame = decode_springvr_datagram(make_springvr_packet(), received_at=12.5)
    assert (frame.device_id, frame.command, frame.counter) == (2, 0, 7)
    assert frame.coordinate_space == "local"
    assert len(frame.positions) == 8 and len(frame.blendshapes) == 53
    assert len(frame.rotations) == 48 and frame.rotations[13] == (0.0, 0.0, 0.0, 1.0)
    assert frame.raw_rotation_norms == (1.0,) * 48
    assert hand_bone_indices("right") == (13,) + tuple(range(18, 33))


def test_decoder_preserves_raw_norm_while_normalizing_control_rotation() -> None:
    rotations = list(((0.0, 0.0, 0.0, 1.0),) * 48)
    rotations[13] = (0.0, 0.0, 0.0, 1.2)
    frame = decode_springvr_datagram(
        make_springvr_packet(rotations=tuple(rotations)), received_at=0.0
    )
    assert frame.raw_rotation_norms[13] == pytest.approx(1.2)
    assert frame.rotations[13] == pytest.approx((0.0, 0.0, 0.0, 1.0))

    rotations[13] = (0.0, 0.0, 0.0, 1.51)
    with pytest.raises(ValueError, match="norm"):
        decode_springvr_datagram(
            make_springvr_packet(rotations=tuple(rotations)), received_at=0.0
        )


@pytest.mark.parametrize("mutation", ["short", "header", "length", "tail", "nan", "zero"])
def test_decoder_rejects_invalid_frames(mutation: str) -> None:
    packet = bytearray(make_springvr_packet())
    if mutation == "short":
        packet.pop()
    elif mutation == "header":
        packet[0] = 0
    elif mutation == "length":
        packet[2:4] = (12).to_bytes(2, "little")
    elif mutation == "tail":
        packet[-1] = 0
    elif mutation == "nan":
        packet[320:324] = b"\x00\x00\xc0\x7f"
    else:
        packet[320:336] = bytes(16)
    with pytest.raises(ValueError):
        decode_springvr_datagram(bytes(packet), received_at=0.0)


def test_udp_receiver_returns_a_decoded_frame() -> None:
    with SpringVrUdpReceiver("127.0.0.1", 0) as receiver:
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender.sendto(make_springvr_packet(counter=19), receiver.address)
        frame = receiver.receive_once(timeout=1.0)
        sender.close()
    assert frame.counter == 19


def test_udp_receiver_uses_injected_high_resolution_receive_clock() -> None:
    class FakeSocket:
        def setsockopt(self, *_args) -> None:
            pass

        def bind(self, address) -> None:
            self.address = address

        def settimeout(self, _timeout) -> None:
            pass

        def recvfrom(self, _size):
            return make_springvr_packet(counter=20), ("192.168.1.4", 7651)

        def close(self) -> None:
            pass

    receiver = SpringVrUdpReceiver(
        "0.0.0.0",
        7652,
        socket_factory=lambda *_args: FakeSocket(),
        clock=lambda: 123.456789,
    )

    frame = receiver.receive_once(timeout=0.0)

    assert frame.received_at == 123.456789


@pytest.mark.parametrize("flag", [2, 255])
def test_decoder_rejects_unknown_coordinate_space_flags(flag: int) -> None:
    packet = bytearray(make_springvr_packet())
    packet[8] = flag
    with pytest.raises(ValueError, match="coordinate"):
        decode_springvr_datagram(bytes(packet), received_at=0.0)


def test_windows_udp_socket_is_exclusive_without_reuseaddr() -> None:
    calls: list[tuple[int, int, int]] = []
    fake = SimpleNamespace(setsockopt=lambda *args: calls.append(args))

    configure_udp_exclusivity(fake, windows=True)

    assert all(option != socket.SO_REUSEADDR for _level, option, _value in calls)
    assert calls == [(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)]


def test_exclusive_fake_socket_rejects_a_second_bind_without_real_udp() -> None:
    bound: set[tuple[str, int]] = set()

    class FakeSocket:
        def __init__(self, *_args) -> None:
            self.address: tuple[str, int] | None = None

        def setsockopt(self, _level: int, option: int, value: int) -> None:
            assert (option, value) == (socket.SO_EXCLUSIVEADDRUSE, 1)

        def bind(self, address: tuple[str, int]) -> None:
            if address in bound:
                raise OSError("exclusive address already in use")
            bound.add(address)
            self.address = address

        def getsockname(self):
            return self.address

        def close(self) -> None:
            if self.address is not None:
                bound.discard(self.address)

    first = SpringVrUdpReceiver("0.0.0.0", 7655, socket_factory=FakeSocket)
    with pytest.raises(OSError, match="already in use"):
        SpringVrUdpReceiver("0.0.0.0", 7655, socket_factory=FakeSocket)
    first.close()
