"""MTR1 stop-and-wait protocol. Software simulation on loopback only."""
import secrets
import socket
import struct
import time

from .ecu import Controller
from .profile import Outputs, PROFILE_ID, STEP_US
from .strategy import LoadSample, MIN_IDLE_RPM, OVERRUN_EXIT_RPM, Status
from .sensors import AirSource, RawAirSample
from .air_charge import decode_air_sample

LOOPBACK = "127.0.0.1"
DEFAULT_PORT = 19226
HEADER = struct.Struct("!4sBBQI")  # magic, version, kind, session, seq
CONFIG = struct.Struct("!HH")     # profile id, step in us
SAMPLE = struct.Struct("!QB")     # virtual us, CKP level
PINS = struct.Struct("!BBBHH")    # coils, injectors, lock, estimated RPM, angle x10
CAM_SAMPLE = struct.Struct("!QBB")
LOAD_SAMPLE = struct.Struct("!QBBHH")  # virtual us, CKP, CAM (2 absent), MAP x100, TPS x10000
SENSOR_SAMPLE = struct.Struct("!QBBBHHH")  # virtual us, CKP, CAM, source, load/IAT/TPS ADC
IDLE_SAMPLE = struct.Struct("!QBBBHHHB")  # SENSOR_SAMPLE and permission to run idle control
NO_CAM = 2
CAM_PHASE = struct.Struct("!H")
INJECTION_PLAN = struct.Struct("!IIB")  # requested/scheduled us, limited
FUEL_PLAN = struct.Struct("!IIHB")  # air/fuel micrograms per cycle, lambda x10000, sensor fault
IDLE_PLAN = struct.Struct("!HHB")  # bypass opening x10000, idle target rpm, overrun cut
SAMPLES = (SAMPLE, CAM_SAMPLE, LOAD_SAMPLE, SENSOR_SAMPLE, IDLE_SAMPLE)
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
        if not 1 <= version <= len(SAMPLES) or self.version not in (None, version):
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
            sample = SAMPLES[version - 1]
            if kind != TICK or len(body) != sample.size:
                return packet(ERROR, sid, seq, b"expected TICK", version=version)
            t_us, *levels = sample.unpack(body)
            sensors = {}
            if version == 3:
                ckp, cam, map100, tps10000 = levels
                if cam > NO_CAM or tps10000 > 10000:
                    return packet(ERROR, sid, seq, b"invalid load sample", version=version)
                levels = [ckp]
                sensors["cam"] = None if cam == NO_CAM else bool(cam)
                sensors["load"] = LoadSample(map100 / 100, tps10000 / 10000)
            elif version >= 4:
                ckp, cam, source, load_adc, iat_adc, tps_adc, *idle = levels
                if cam > NO_CAM:
                    return packet(ERROR, sid, seq, b"invalid cam sample", version=version)
                if idle:
                    if idle[0] not in (0, 1) or source != AirSource.MAP:
                        return packet(ERROR, sid, seq, b"invalid idle sample", version=version)
                    sensors["idle_enabled"] = bool(idle[0])
                try:
                    sensors["sensors"] = RawAirSample(AirSource(source), load_adc, iat_adc, tps_adc)
                except ValueError:
                    return packet(ERROR, sid, seq, b"invalid ADC sample", version=version)
                levels = [ckp]
                sensors["cam"] = None if cam == NO_CAM else bool(cam)
            if t_us != (seq - 1) * STEP_US or any(level not in (0, 1) for level in levels):
                return packet(ERROR, sid, seq, b"invalid time or sensor level", version=version)
            pins, status = self.controller.step(t_us, *map(bool, levels), **sensors)
            answer = PINS.pack(pins.coils, pins.injectors, status.synced, status.rpm, status.crank_d10)
            if version >= 2:
                phase = NO_PHASE if status.phase_d10 is None else status.phase_d10
                answer += CAM_PHASE.pack(phase)
            if version >= 3:
                answer += INJECTION_PLAN.pack(status.injector_requested_us,
                                              status.injector_scheduled_us,
                                              status.injection_limited)
            if version >= 4:
                answer += FUEL_PLAN.pack(round(status.air_charge_mg * 1000),
                                         round(status.cycle_fuel_mg * 1000),
                                         round(status.target_lambda * 10000), status.sensor_fault)
            if version == 5:
                answer += IDLE_PLAN.pack(round(status.idle_bypass * 10000),
                                         status.idle_target_rpm, status.overrun_cut)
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
    def __init__(self, port: int, *, timeout: float = 0.1, attempts: int = 5,
                 cam: bool = False, load_fueling: bool = False,
                 air_source: AirSource | None = None, idle_control: bool = False):
        if attempts < 1 or timeout <= 0:
            raise ValueError("timeout and attempts must be positive")
        if idle_control and air_source != AirSource.MAP:
            raise ValueError("idle control requires MAP sensor samples")
        self.version = 5 if idle_control else 4 if air_source is not None else 3 if load_fueling else 2 if cam else 1
        self.air_source = air_source
        self.cam = cam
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

    def step(self, t_us: int, ckp: bool, cam: bool | None = None, *,
             load: LoadSample | None = None,
             sensors: RawAirSample | None = None,
             idle_enabled: bool | None = None) -> tuple[Outputs, Status]:
        if t_us != (self.seq - 1) * STEP_US:
            raise ProtocolError("engine clock does not match next step")
        if (self.cam != (cam is not None) or (self.version == 3) != (load is not None)
                or (self.version >= 4) != (sensors is not None)
                or (self.version == 5) != (idle_enabled is not None)
                or (idle_enabled is not None and type(idle_enabled) is not bool)):
            raise ProtocolError("sensor sample does not match link configuration")
        if sensors is not None:
            if sensors.source != self.air_source:
                raise ProtocolError("air sensor source does not match link configuration")
            sample = SENSOR_SAMPLE.pack(t_us, ckp, NO_CAM if cam is None else cam,
                                        sensors.source, sensors.load_adc, sensors.iat_adc, sensors.tps_adc)
            if self.version == 5:
                sample += bytes((idle_enabled,))
        elif load is not None:
            if not (load.manifold_kpa is not None and 0 <= load.manifold_kpa <= 655.35
                    and 0 <= load.throttle <= 1):
                raise ProtocolError("load sensor value out of range")
            sample = LOAD_SAMPLE.pack(t_us, ckp, NO_CAM if cam is None else cam,
                                      round(load.manifold_kpa * 100), round(load.throttle * 10000))
        else:
            sample = CAM_SAMPLE.pack(t_us, ckp, cam) if self.cam else SAMPLE.pack(t_us, ckp)
        result = self._exchange(TICK, sample)
        expected = PINS.size + (CAM_PHASE.size if self.version >= 2 else 0)
        if self.version >= 3:
            expected += INJECTION_PLAN.size
        if self.version >= 4:
            expected += FUEL_PLAN.size
        if self.version == 5:
            expected += IDLE_PLAN.size
        if len(result) != expected:
            raise ProtocolError("invalid pin response size")
        coils, injectors, sync, rpm, angle = PINS.unpack_from(result)
        if coils > 15 or injectors > 15 or sync > 1 or angle >= 3600:
            raise ProtocolError("invalid pins or diagnostic values")
        phase = None
        if self.version >= 2:
            (estimate,) = CAM_PHASE.unpack_from(result, PINS.size)
            if estimate != NO_PHASE:
                if not self.cam or not sync or estimate >= 7200 or estimate % 3600 != angle:
                    raise ProtocolError("invalid phase estimate")
                phase = estimate
        requested = scheduled = limited = 0
        if self.version >= 3:
            requested, scheduled, limited = INJECTION_PLAN.unpack_from(result, PINS.size + CAM_PHASE.size)
            if scheduled > requested or limited > 1:
                raise ProtocolError("invalid injection plan")
        air = fuel = target = fault = 0
        if self.version >= 4:
            air, fuel, target, fault = FUEL_PLAN.unpack_from(
                result, PINS.size + CAM_PHASE.size + INJECTION_PLAN.size)
            if fault > 1:
                raise ProtocolError("invalid sensor diagnostics")
        bypass = idle_target = None
        cut = self.version == 4 and bool(sync) and target == 0 and fuel == 0
        if self.version == 5:
            opening, idle_target, cut_bit = IDLE_PLAN.unpack_from(result, expected - IDLE_PLAN.size)
            if opening > 10000 or not MIN_IDLE_RPM <= idle_target < OVERRUN_EXIT_RPM or cut_bit > 1:
                raise ProtocolError("invalid idle diagnostics")
            bypass, cut = opening / 10000, bool(cut_bit)
        self.seq += 1
        return Outputs(coils, injectors), Status(bool(sync), rpm, angle, phase,
                                               load=decode_air_sample(sensors, t_us=t_us) if sensors else load,
                                               injector_requested_us=requested,
                                               injector_scheduled_us=scheduled,
                                               injection_limited=bool(limited),
                                               air_charge_mg=air / 1000, cycle_fuel_mg=fuel / 1000,
                                               target_lambda=target / 10000, sensor_fault=bool(fault),
                                               overrun_cut=cut, idle_bypass=bypass,
                                               idle_target_rpm=idle_target)
