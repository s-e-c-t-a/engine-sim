"""MTR1/v1 and v2 stop-and-wait protocol. Software simulation on loopback only."""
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
CAM_SAMPLE = struct.Struct("!QBB")
CAM_PHASE = struct.Struct("!H")
NO_PHASE = 0xFFFF
OPEN, TICK, ACK, ERROR = 1, 2, 0x80, 0xFF


class ProtocolError(ValueError):
    pass


def packet(kind: int, session: int, seq: int, body: bytes, *, version: int = 1) -> bytes:
    return HEADER.pack(b"MTR1", version, kind, session, seq) + body


def header(raw: bytes, *, version: int = 1) -> tuple[int, int, int] | None:
    if not HEADER.size <= len(raw) <= 128:
        return None
    magic, received_version, kind, session, seq = HEADER.unpack_from(raw)
    if magic != b"MTR1" or received_version != version or session == 0:
        return None
    return kind, session, seq


class Session:
    """One engine per ECU process. Only a validated next request mutates state."""
    def __init__(self, controller: Controller | None = None):
        self.controller = Controller() if controller is None else controller
        self.owner: tuple[tuple[str, int], int] | None = None
        self.seq = -1
        self.version = None
        self.last_request = self.last_reply = b""

    def reply(self, raw: bytes, peer: tuple[str, int]) -> bytes | None:
        version = raw[4] if len(raw) >= HEADER.size else 0
        if version not in (1, 2) or self.version not in (None, version):
            return None
        decoded = header(raw, version=version)
        if decoded is None:
            return None
        kind, sid, seq = decoded
        if self.owner is not None and (peer, sid) != self.owner:
            return None
        if seq == self.seq and raw == self.last_request:
            return self.last_reply
        if seq != self.seq + 1:
            return packet(ERROR, sid, seq, b"unexpected sequence", version=version)
        body = raw[HEADER.size:]
        if seq == 0:
            if kind != OPEN or body != CONFIG.pack(PROFILE_ID, STEP_US):
                return packet(ERROR, sid, seq, b"expected OPEN with test profile and step", version=version)
            answer = body
        else:
            sample = CAM_SAMPLE if version == 2 else SAMPLE
            if kind != TICK or len(body) != sample.size:
                return packet(ERROR, sid, seq, b"expected TICK", version=version)
            t_us, *levels = sample.unpack(body)
            if t_us != (seq - 1) * STEP_US or any(level not in (0, 1) for level in levels):
                return packet(ERROR, sid, seq, b"invalid time or sensor level", version=version)
            pins, status = self.controller.step(t_us, *map(bool, levels))
            answer = PINS.pack(pins.coils, pins.injectors, status.synced, status.rpm, status.crank_d10)
            if version == 2:
                phase = NO_PHASE if status.phase_d10 is None else status.phase_d10
                answer += CAM_PHASE.pack(phase)
        self.version = version
        self.owner, self.seq = (peer, sid), seq
        self.last_request, self.last_reply = raw, packet(kind | ACK, sid, seq, answer, version=version)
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
    def __init__(self, port: int, *, timeout: float = 0.1, attempts: int = 5, cam: bool = False):
        if attempts < 1 or timeout <= 0:
            raise ValueError("timeout and attempts must be positive")
        self.version = 2 if cam else 1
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
        request = packet(kind, self.session, self.seq, payload, version=self.version)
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
                decoded = header(raw, version=self.version)
                if decoded is None or decoded[1:] != (self.session, self.seq):
                    continue
                if decoded[0] == ERROR:
                    raise ProtocolError(raw[HEADER.size:].decode("ascii", errors="replace"))
                if decoded[0] == (kind | ACK):
                    return raw[HEADER.size:]
        raise TimeoutError(f"no ECU answer for seq={self.seq}; engine step not applied")

    def step(self, t_us: int, ckp: bool, cam: bool | None = None) -> tuple[Outputs, Status]:
        if t_us != (self.seq - 1) * STEP_US:
            raise ProtocolError("engine clock does not match next step")
        has_cam = self.version == 2
        if has_cam != (cam is not None):
            raise ProtocolError("cam level does not match protocol version")
        sample = CAM_SAMPLE.pack(t_us, ckp, cam) if has_cam else SAMPLE.pack(t_us, ckp)
        result = self._exchange(TICK, sample)
        if len(result) != PINS.size + (CAM_PHASE.size if has_cam else 0):
            raise ProtocolError("invalid pin response size")
        coils, injectors, sync, rpm, angle = PINS.unpack_from(result)
        if coils > 15 or injectors > 15 or sync > 1 or angle >= 3600:
            raise ProtocolError("invalid pins or diagnostic values")
        phase = None
        if has_cam:
            (estimate,) = CAM_PHASE.unpack_from(result, PINS.size)
            if estimate != NO_PHASE:
                if not sync or estimate >= 7200 or estimate % 3600 != angle:
                    raise ProtocolError("invalid phase estimate")
                phase = estimate
        self.seq += 1
        return Outputs(coils, injectors), Status(bool(sync), rpm, angle, phase)
