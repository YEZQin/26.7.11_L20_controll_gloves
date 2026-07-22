from __future__ import annotations

import socket
import time

from .pico_protocol import (
    PICO_DISCOVER,
    PICO_MAGIC,
    PICO_PACKET_SIZE,
    PICO_READY,
    PicoHandFrame,
    decode_pico_packet,
)


class PicoUdpReceiver:
    """Receive one PICO protocol datagram at a time from an exclusive UDP socket."""

    def __init__(self, host: str, port: int) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._closed = False
        try:
            self.socket.bind((host, port))
        except Exception:
            self.socket.close()
            self._closed = True
            raise

    @property
    def address(self) -> tuple[str, int]:
        host, port = self.socket.getsockname()[:2]
        return str(host), int(port)

    def receive_once(self, *, timeout: float | None = None) -> PicoHandFrame | None:
        self.socket.settimeout(timeout)
        data, source = self.socket.recvfrom(65535)
        endpoint = (str(source[0]), int(source[1]))
        if data == PICO_DISCOVER:
            self.socket.sendto(PICO_READY, source)
            return None
        if len(data) == PICO_PACKET_SIZE or data.startswith(PICO_MAGIC):
            return decode_pico_packet(
                data, received_at=time.perf_counter(), source=endpoint
            )
        return None

    def close(self) -> None:
        if not self._closed:
            self.socket.close()
            self._closed = True

    def __enter__(self) -> "PicoUdpReceiver":
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()
