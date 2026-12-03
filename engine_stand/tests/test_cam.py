import unittest

from engine_stand import wire
from engine_stand.ecu import Controller
from engine_stand.profile import cam_level, crank_level


class CamTests(unittest.TestCase):
    def test_phase_loss_and_recovery(self):
        for initial in (0, 360):
            with self.subTest(initial=initial):
                ecu = Controller()
                starts = []
                previous = 0
                coil_starts = []
                previous_coils = 0
                for step in range(11_000):
                    angle = initial + step
                    level = cam_level(angle) if step < 3000 or step >= 7000 else step < 5000
                    pins, status = ecu.step(step * 100, crank_level(angle), level)
                    if status.phase_d10 is not None:
                        error = (status.phase_d10 / 10 - angle + 360) % 720 - 360
                        self.assertLess(abs(error), 2)
                    if step in (2999, 8999):
                        self.assertIsNotNone(status.phase_d10)
                    if step in (4500, 6500):
                        self.assertTrue(status.synced)
                        self.assertIsNone(status.phase_d10)
                    if pins.injectors and not previous:
                        starts.append((step, pins.injectors))
                    if pins.coils and not previous_coils:
                        coil_starts.append((step, pins.coils))
                    previous = pins.injectors
                    previous_coils = pins.coils
                phased = [mask for step, mask in starts if 9300 <= step < 10_020]
                self.assertEqual(len(phased), 4)
                order = [1, 4, 8, 2] * 2
                self.assertEqual(phased, order[order.index(phased[0]):][:4])
                fallback = [mask for step, mask in starts if 5700 < step < 6900]
                self.assertEqual(set(fallback), {6, 9})
                phased_coils = [mask for step, mask in coil_starts if 9300 <= step < 10_020]
                self.assertEqual(len(phased_coils), 4)
                self.assertEqual(phased_coils, order[order.index(phased_coils[0]):][:4])
                fallback_coils = [mask for step, mask in coil_starts if 5700 < step < 6900]
                self.assertEqual(set(fallback_coils), {6, 9})

    def test_extra_pulses_prevent_phase_lock(self):
        ecu = Controller()
        for angle in range(3000):
            _, status = ecu.step(angle * 100, crank_level(angle), cam_level(angle % 360))
            self.assertIsNone(status.phase_d10)

    def test_crank_loss_clears_phase_and_outputs(self):
        ecu = Controller()
        for angle in range(2000):
            _, status = ecu.step(angle * 100, crank_level(angle), cam_level(angle))
        self.assertIsNotNone(status.phase_d10)
        for angle in range(2000, 2600):
            pins, status = ecu.step(angle * 100, False, cam_level(angle))
        self.assertFalse(status.synced)
        self.assertIsNone(status.phase_d10)
        self.assertEqual((pins.coils, pins.injectors), (0, 0))

    def test_v2_duplicate_and_bad_cam_level(self):
        ecu = Controller()
        session = wire.Session(ecu)
        peer = (wire.LOOPBACK, 19227)

        def request(kind, seq, payload):
            return wire.packet(kind, 1, seq, payload, version=2)

        def send(raw):
            return session.reply(raw, peer)

        send(request(wire.OPEN, 0, wire.CONFIG.pack(1, 100)))
        rejected = send(request(wire.TICK, 1, wire.CAM_SAMPLE.pack(0, 1, 2)))
        self.assertEqual(wire.header(rejected, version=2), (wire.ERROR, 1, 1))
        for angle in range(1800):
            raw = request(wire.TICK, angle + 1, wire.CAM_SAMPLE.pack(
                angle * 100, crank_level(angle), cam_level(angle)))
            reply = send(raw)
            if angle == 1581:  # End of the pulse that establishes phase.
                self.assertEqual(send(raw), reply)
                self.assertEqual(wire.CAM_PHASE.unpack_from(
                    reply, wire.HEADER.size + wire.PINS.size), (1410,))
