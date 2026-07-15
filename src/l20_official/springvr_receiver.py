from __future__ import annotations

import socket
import time

from .springvr_protocol import SpringVrFrame, decode_springvr_datagram


class SpringVrUdpReceiver:
    def __init__(self, host: str = "0.0.0.0", port: int = 7655) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((host, port))

    @property
    def address(self) -> tuple[str, int]:
        host, port = self.socket.getsockname()[:2]
        return str(host), int(port)

    def receive_once(self, *, timeout: float | None = None) -> SpringVrFrame:
        self.socket.settimeout(timeout)
        payload, _sender = self.socket.recvfrom(2048)
        return decode_springvr_datagram(payload, received_at=time.monotonic())

    def close(self) -> None:
        self.socket.close()

    def __enter__(self) -> "SpringVrUdpReceiver":
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()
