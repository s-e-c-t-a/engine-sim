"""MTR1/v1 stop-and-wait protocol. Software simulation on loopback only."""
import secrets
import socket
import struct
import time

from .ecu import Controller
from .profile import Outputs, PROFILE_ID, STEP_US
from .strategy import Status

LOOPBACK = "127.0.0.1"
DEFAULT_PORT = 19226
HEADER = struct.Struct("!4sBBQI")  # magic, version, kind, session, seq
CONFIG = struct.Struct("!HH")     # profile id, step in us
SAMPLE = struct.Struct("!QB")     # virtual us, CKP level
PINS = struct.Struct("!BBBHH")    # coils, injectors, lock, estimated RPM, angle x10
OPEN, TICK, ACK, ERROR = 1, 2, 0x80, 0xFF


class ProtocolError(ValueError):
    pass


def packet(kind: int, session: int, seq: int, body: bytes) -> bytes:
    return HEADER.pack(b"MTR1", 1, kind, session, seq) + body


def header(raw: bytes) -> tuple[int, int, int] | None:
    if not HEADER.size <= len(raw) <= 128:
        return None
    magic, version, kind, session, seq = HEADER.unpack_from(raw)
    if magic != b"MTR1" or version != 1 or session == 0:
        return None
    return kind, session, seq


class Session:
    """One engine per ECU process. Only a validated next request mutates state."""
    def __init__(self, controller: Controller | None = None):
        self.controller = Controller() if controller is None else controller
        self.owner: tuple[tuple[str, int], int] | None = None
        self.seq = -1
        self.last_request = self.last_reply = b""

    def reply(self, raw: bytes, peer: tuple[str, int]) -> bytes | None:
        decoded = header(raw)
        if decoded is None:
            return None
        kind, sid, seq = decoded
        if self.owner is not None and (peer, sid) != self.owner:
            return None
        if seq == self.seq and raw == self.last_request:
            return self.last_reply
        if seq != self.seq + 1:
            return packet(ERROR, sid, seq, b"unexpected sequence")
        body = raw[HEADER.size:]
        if seq == 0:
            if kind != OPEN or body != CONFIG.pack(PROFILE_ID, STEP_US):
                return packet(ERROR, sid, seq, b"expected OPEN with test profile and step")
            answer = body
        else:
            if kind != TICK or len(body) != SAMPLE.size:
                return packet(ERROR, sid, seq, b"expected TICK")
            t_us, ckp = SAMPLE.unpack(body)
            if t_us != (seq - 1) * STEP_US or ckp not in (0, 1):
                return packet(ERROR, sid, seq, b"invalid time or CKP level")
            pins, status = self.controller.step(t_us, bool(ckp))
            answer = PINS.pack(pins.coils, pins.injectors, status.synced, status.rpm, status.crank_d10)
        self.owner, self.seq = (peer, sid), seq
        self.last_request, self.last_reply = raw, packet(kind | ACK, sid, seq, answer)
        return self.last_reply


def serve(port: int, drop_reply_seq: int | None = None, *, controller: Controller | None = None) -> None:
    session = Session(controller)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((LOOPBACK, port))
        print(f"READY {sock.getsockname()[1]}", flush=True)
        while True:
            raw, peer = sock.recvfrom(65535)
            result = session.reply(raw, peer)
            if result is None:
                continue
            if drop_reply_seq == session.seq and result == session.last_reply:
                drop_reply_seq = None  # test fault: execute once, lose only the answer
                continue
            sock.sendto(result, peer)


class Link:
    def __init__(self, port: int, *, timeout: float = 0.1, attempts: int = 5):
        if attempts < 1 or timeout <= 0:
            raise ValueError("timeout and attempts must be positive")
        self.timeout, self.attempts = timeout, attempts
        self.session = secrets.randbits(64) or 1
        self.seq = self.retries = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.connect((LOOPBACK, port))
            config = CONFIG.pack(PROFILE_ID, STEP_US)
            if self._exchange(OPEN, config) != config:
                raise ProtocolError("incompatible ECU configuration")
            self.seq = 1
        except BaseException:
            self.sock.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.sock.close()

    def _exchange(self, kind: int, payload: bytes) -> bytes:
        if self.seq > 0xFFFFFFFF:
            raise ProtocolError("session exhausted")
        request = packet(kind, self.session, self.seq, payload)
        for attempt in range(self.attempts):
            self.retries += int(attempt > 0)
            self.sock.send(request)
            deadline = time.monotonic() + self.timeout
            while (remaining := deadline - time.monotonic()) > 0:
                self.sock.settimeout(remaining)
                try:
                    raw = self.sock.recv(65535)
                except socket.timeout:
                    break
                decoded = header(raw)
                if decoded is None or decoded[1:] != (self.session, self.seq):
                    continue
                if decoded[0] == ERROR:
                    raise ProtocolError(raw[HEADER.size:].decode("ascii", errors="replace"))
                if decoded[0] == (kind | ACK):
                    return raw[HEADER.size:]
        raise TimeoutError(f"no ECU answer for seq={self.seq}; engine step not applied")

    def step(self, t_us: int, ckp: bool) -> tuple[Outputs, Status]:
        if t_us != (self.seq - 1) * STEP_US:
            raise ProtocolError("engine clock does not match next step")
        result = self._exchange(TICK, SAMPLE.pack(t_us, ckp))
        if len(result) != PINS.size:
            raise ProtocolError("invalid pin response size")
        coils, injectors, sync, rpm, angle = PINS.unpack(result)
        if coils > 15 or injectors > 15 or sync > 1 or angle >= 3600:
            raise ProtocolError("invalid pins or diagnostic values")
        self.seq += 1
        return Outputs(coils, injectors), Status(bool(sync), rpm, angle)
