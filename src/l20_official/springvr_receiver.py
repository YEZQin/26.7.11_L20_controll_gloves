from __future__ import annotations

import socket
import sys
import time
from typing import Callable

from .springvr_protocol import SpringVrFrame, decode_springvr_datagram


def configure_udp_exclusivity(sock: object, *, windows: bool | None = None) -> None:
    """Make the Windows listener exclusive; never enable UDP address reuse."""
    selected = sys.platform == "win32" if windows is None else windows
    if selected:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)  # type: ignore[attr-defined]


class SpringVrUdpReceiver:
    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 7652,
        *,
        socket_factory=socket.socket,
        clock: Callable[[], float] = time.perf_counter,
    ) -> None:
        self._clock = clock
        self.socket = socket_factory(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            configure_udp_exclusivity(self.socket)
            self.socket.bind((host, port))
        except Exception:
            self.socket.close()
            raise

    @property
    def address(self) -> tuple[str, int]:
        host, port = self.socket.getsockname()[:2]
        return str(host), int(port)

    def receive_once(self, *, timeout: float | None = None) -> SpringVrFrame:
        self.socket.settimeout(timeout)
        payload, _sender = self.socket.recvfrom(2048)
        return decode_springvr_datagram(payload, received_at=self._clock())

    def close(self) -> None:
        self.socket.close()

    def __enter__(self) -> "SpringVrUdpReceiver":
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()
