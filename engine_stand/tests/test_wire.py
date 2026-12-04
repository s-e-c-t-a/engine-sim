import socket
import threading
import unittest
from unittest.mock import patch

from engine_stand import wire
from engine_stand.profile import PROFILE_ID, STEP_US


class WireTests(unittest.TestCase):
    peer = ("127.0.0.1", 12345)

    def test_wire_vectors(self):
        session = wire.Session()
        # Independent byte vectors: session 1, profile 1, dt=100 us.
        self.assertEqual(
            session.reply(bytes.fromhex("4d545231 01 01 0000000000000001 00000000 0001 0064"), self.peer),
            bytes.fromhex("4d545231 01 81 0000000000000001 00000000 0001 0064"))
        self.assertEqual(
            session.reply(bytes.fromhex("4d545231 01 02 0000000000000001 00000001 0000000000000000 01"), self.peer),
            bytes.fromhex("4d545231 01 82 0000000000000001 00000001 00 00 00 0000 0000"))

    def assert_rejected(self, server, request):
        _, _, _, session, seq = wire.HEADER.unpack_from(request)
        reply = server.reply(request, self.peer)
        self.assertEqual(wire.header(reply or b""), (wire.ERROR, session, seq))

    def test_v3_load_sample_is_applied_once(self):
        server = wire.Session()
        def request(kind, seq, body):
            return wire.packet(kind, 7, seq, body, version=3)

        server.reply(request(wire.OPEN, 0, wire.CONFIG.pack(PROFILE_ID, STEP_US)), self.peer)
        bad = request(wire.TICK, 1, wire.LOAD_SAMPLE.pack(0, 1, 2, 4200, 10001))
        good = request(wire.TICK, 1, wire.LOAD_SAMPLE.pack(0, 1, 2, 4200, 610))
        with patch.object(server.controller, "step", wraps=server.controller.step) as step:
            self.assertEqual(wire.header(server.reply(bad, self.peer), version=3), (wire.ERROR, 7, 1))
            first = server.reply(good, self.peer)
            self.assertEqual(server.reply(good, self.peer), first)
            self.assertEqual(wire.CAM_PHASE.unpack_from(first, wire.HEADER.size + wire.PINS.size),
                             (wire.NO_PHASE,))
            step.assert_called_once_with(0, True, cam=None, load=wire.LoadSample(42.0, 0.061))

    def test_sequence_and_time_guards(self):
        server = wire.Session()
        hello = wire.packet(wire.OPEN, 7, 0, wire.CONFIG.pack(PROFILE_ID, STEP_US))
        tick = wire.packet(wire.TICK, 7, 1, wire.SAMPLE.pack(0, 1))
        reply = server.reply(hello, self.peer)
        self.assertEqual(server.reply(hello, self.peer), reply)
        with patch.object(server.controller, "step", wraps=server.controller.step) as count:
            for bad in (tick[:-1], wire.packet(wire.TICK, 7, 1, wire.SAMPLE.pack(100, 1)),
                        wire.packet(wire.TICK, 7, 1, wire.SAMPLE.pack(0, 2)),
                        wire.packet(wire.TICK, 7, 2, wire.SAMPLE.pack(100, 0))):
                self.assert_rejected(server, bad)
            self.assertIsNone(server.reply(tick, ("127.0.0.1", 11111)))
            self.assertIsNone(server.reply(wire.packet(wire.OPEN, 8, 0, hello[18:]), self.peer))
            self.assertEqual(count.call_count, 0)
            first = server.reply(tick, self.peer)
            self.assertEqual(server.reply(tick, self.peer), first)   # lost answer
            for bad in (hello, tick[:-1] + bytes([0])):             # stale/reused seq
                self.assert_rejected(server, bad)
            count.assert_called_once_with(0, True)

    def test_v5_idle_permission_and_retry(self):
        server = wire.Session()

        def request(kind, seq, body):
            return wire.packet(kind, 7, seq, body, version=5)

        def tick(seq, enabled):
            return request(wire.TICK, seq, wire.IDLE_SAMPLE.pack(
                (seq - 1) * STEP_US, 1, wire.NO_CAM, 1, 1200, 2048, 410, enabled))

        server.reply(request(wire.OPEN, 0, wire.CONFIG.pack(PROFILE_ID, STEP_US)), self.peer)
        with patch.object(server.controller, "step", wraps=server.controller.step) as step:
            bad = server.reply(tick(1, 2), self.peer)
            self.assertEqual(wire.header(bad, version=5), (wire.ERROR, 7, 1))
            first = server.reply(tick(1, 1), self.peer)
            self.assertEqual(server.reply(tick(1, 1), self.peer), first)
            self.assertEqual(step.call_count, 1)
            self.assertEqual(wire.IDLE_PLAN.unpack(first[-wire.IDLE_PLAN.size:]), (4000, 900, 0))
            off = server.reply(tick(2, 0), self.peer)
            self.assertEqual(wire.IDLE_PLAN.unpack(off[-wire.IDLE_PLAN.size:]), (0, 900, 0))

    def test_dropped_request_and_stale_reply_over_udp(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind((wire.LOOPBACK, 0))
            sock.settimeout(3)
            errors = []

            def responder():
                try:
                    server = wire.Session()
                    dropped = False
                    hello_reply = None
                    while True:
                        raw, peer = sock.recvfrom(1024)
                        decoded = wire.header(raw)
                        assert decoded is not None
                        if decoded[0] == wire.TICK and not dropped:
                            dropped = True    # request lost BEFORE ECU sees it
                            continue
                        reply = server.reply(raw, peer)
                        assert reply is not None
                        if decoded[0] == wire.TICK:
                            assert hello_reply is not None
                            sock.sendto(hello_reply, peer)  # stale, same session
                            sock.sendto(reply, peer)
                            return
                        hello_reply = reply
                        sock.sendto(reply, peer)
                except Exception as exc:
                    errors.append(exc)

            thread = threading.Thread(target=responder)
            thread.start()
            try:
                with wire.Link(sock.getsockname()[1], timeout=0.1) as link:
                    pins, status = link.step(0, True)
                    self.assertFalse(status.synced)
                    self.assertEqual(pins.coils, 0)
                    self.assertGreaterEqual(link.retries, 1)
            finally:
                thread.join()
            self.assertFalse(errors, errors)

    def test_bounded_timeout(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as silent:
            silent.bind((wire.LOOPBACK, 0))
            with self.assertRaises(TimeoutError):
                wire.Link(silent.getsockname()[1], timeout=0.01, attempts=2)


if __name__ == "__main__":
    unittest.main()
