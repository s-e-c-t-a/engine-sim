"""Client for the software-only ECU virtual-time UDP prototype."""
from __future__ import annotations

from dataclasses import dataclass
import secrets
import socket
import struct
import time
from typing import Iterable

HEADER = struct.Struct(">4sBBHQII")
HELLO, RESET, STEP, ERROR = 1, 2, 3, 255
MAGIC, VERSION = b"ESIM", 1
STEP_REQUEST = struct.Struct(">QHH")
EDGE = struct.Struct(">HBB")
STEP_RESPONSE = struct.Struct(">QHHHHHH")
CHANGE = struct.Struct(">HH")
MAX_DATAGRAM = 1200


class ProtocolError(RuntimeError):
    """The peer rejected a request or returned an invalid response."""


def encode_packet(kind: int, session: int, seq: int, payload: bytes = b"") -> bytes:
    return HEADER.pack(MAGIC, VERSION, kind, 0, session, seq, len(payload)) + payload


def decode_packet(packet: bytes) -> tuple[int, int, int, bytes]:
    if len(packet) < HEADER.size:
        raise ProtocolError("truncated header")
    magic, version, kind, reserved, session, seq, length = HEADER.unpack_from(packet)
    if (magic != MAGIC or version != VERSION or reserved != 0 or
            length != len(packet) - HEADER.size or len(packet) > MAX_DATAGRAM):
        raise ProtocolError("invalid header or length")
    return kind, session, seq, packet[HEADER.size:]


@dataclass(frozen=True)
class StepResult:
    start: int
    ticks: int
    initial_mask: int
    final_mask: int
    rpm: int
    angle_deg: int
    changes: tuple[tuple[int, int], ...]


class EcuClient:
    def __init__(self, host: str = "127.0.0.1", port: int = 19026,
                 timeout: float = 0.5, retries: int = 5):
        if timeout <= 0 or retries < 1:
            raise ValueError("timeout and retries must be positive")
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.connect((host, port))
        self.timeout, self.retries = timeout, retries
        self.session = secrets.randbits(64) or 1
        self.seq = 0
        self.tick = 0
        try:
            payload = self._request(HELLO)
            if len(payload) != 8:
                raise ProtocolError("invalid hello response")
            self.clock_hz, self.max_step, self.channels = struct.unpack(">IHH", payload)
            if self.clock_hz == 0 or not 1 <= self.max_step <= 256 or self.channels != 4:
                raise ProtocolError("unsupported ECU configuration")
        except BaseException:
            self.socket.close()
            raise

    def close(self) -> None:
        self.socket.close()

    def __enter__(self) -> EcuClient:
        return self

    def __exit__(self, *args: object) -> None:
        self.close()

    def _request(self, kind: int, payload: bytes = b"") -> bytes:
        if self.seq > 0xFFFFFFFF:
            raise ProtocolError("sequence exhausted; restart the bridge")
        request = encode_packet(kind, self.session, self.seq, payload)
        if len(request) > MAX_DATAGRAM:
            raise ValueError("request exceeds datagram limit")
        for _ in range(self.retries):
            self.socket.send(request)
            deadline = time.monotonic() + self.timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self.socket.settimeout(remaining)
                try:
                    raw = self.socket.recv(65535)
                except socket.timeout:
                    break
                try:
                    response_kind, session, seq, body = decode_packet(raw)
                except ProtocolError:
                    continue
                if session != self.session or seq != self.seq:
                    continue
                if response_kind == ERROR:
                    raise ProtocolError(body.decode("utf-8", errors="replace"))
                if response_kind != kind | 0x80:
                    raise ProtocolError("unexpected response type")
                self.seq += 1
                return body
        raise TimeoutError("ECU did not respond; virtual time was not advanced locally")

    def reset(self) -> None:
        if self._request(RESET):
            raise ProtocolError("unexpected reset payload")
        self.tick = 0

    def step(self, ticks: int, edges: Iterable[tuple[int, int]] = ()) -> StepResult:
        if not 1 <= ticks <= self.max_step:
            raise ValueError("step outside supported range")
        edge_list = list(edges)
        previous = -1
        for offset, level in edge_list:
            if not previous < offset < ticks or level not in (0, 1):
                raise ValueError("edges must have increasing offsets and binary levels")
            previous = offset
        payload = bytearray(STEP_REQUEST.pack(self.tick, ticks, len(edge_list)))
        for offset, level in edge_list:
            payload += EDGE.pack(offset, level, 0)
        response = self._request(STEP, payload)
        if len(response) < STEP_RESPONSE.size:
            raise ProtocolError("truncated step response")
        start, actual_ticks, count, initial, final, rpm, angle = STEP_RESPONSE.unpack_from(response)
        if (start != self.tick or actual_ticks != ticks or
                len(response) != STEP_RESPONSE.size + count * CHANGE.size or
                initial & ~0x1FFF or final & ~0x1FFF):
            raise ProtocolError("invalid step response")
        changes = tuple(CHANGE.unpack_from(response, STEP_RESPONSE.size + i * CHANGE.size)
                        for i in range(count))
        previous, current = -1, initial
        for offset, mask in changes:
            if not previous < offset < ticks or mask & ~0x1FFF or mask == current:
                raise ProtocolError("invalid output event")
            previous, current = offset, mask
        if current != final:
            raise ProtocolError("output events do not match final state")
        self.tick += ticks
        return StepResult(start, ticks, initial, final, rpm, angle, changes)
