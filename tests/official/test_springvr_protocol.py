import socket

import pytest

from l20_official.springvr_protocol import decode_springvr_datagram, hand_bone_indices
from l20_official.springvr_receiver import SpringVrUdpReceiver

from .springvr_packets import make_springvr_packet


def test_decoder_reads_documented_1093_byte_layout() -> None:
    frame = decode_springvr_datagram(make_springvr_packet(), received_at=12.5)
    assert (frame.device_id, frame.command, frame.counter) == (2, 0, 7)
    assert frame.coordinate_space == "local"
    assert len(frame.positions) == 8 and len(frame.blendshapes) == 53
    assert len(frame.rotations) == 48 and frame.rotations[13] == (0.0, 0.0, 0.0, 1.0)
    assert hand_bone_indices("right") == (13,) + tuple(range(18, 33))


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
