"""HTTP viewers observe a live native run without changing its UDP trace."""
import base64
from contextlib import contextmanager
import json
import os
from pathlib import Path
from queue import Queue
import re
import signal
import subprocess
import sys
import tempfile
from threading import Thread
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from engine_stand.tests.test_demo import demo

_LIB = os.environ.get("STAND_NATIVE_LIB")


class Browser:
    def __init__(self, url: str):
        self.url = url
        with urlopen(url, timeout=3) as response:
            page = response.read().decode()
        token = re.search(r'<meta name="stand-token" content="([^"]+)">', page)
        if token is None:
            raise AssertionError(f"not a live stand page: {url}")
        self.token = token[1]

    def get(self, audio_after: int | None = None) -> dict:
        path = "api/state" if audio_after is None else f"api/state?audio_after={audio_after}"
        with urlopen(self.url + path, timeout=3) as response:
            return json.load(response)

    def post(self, *, authorized=True, **changes):
        headers = {"Content-Type": "application/json"}
        if authorized:
            headers["X-Stand-Token"] = self.token
        request = Request(self.url + "api/control", data=json.dumps(changes).encode(), headers=headers)
        with urlopen(request, timeout=3) as response:
            assert json.load(response) == {"ok": True}

    def wait(self, match, timeout=25) -> dict:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            state = self.get()
            if state["error"]:
                raise AssertionError(state["error"])
            if match(state):
                return state
            time.sleep(0.025)
        raise AssertionError(f"expected state not reached at {self.get()['t_us']} us")


@contextmanager
def panel(*flags):
    assert _LIB is not None
    cmd = [sys.executable, "-B", "-m", "engine_stand.live", "--native", _LIB, *flags]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as proc:
        ready: Queue[str] = Queue()
        out = proc.stdout
        assert out is not None
        Thread(target=lambda: ready.put(out.readline()), daemon=True).start()
        try:
            url = ready.get(timeout=10).strip()
            if not url.startswith("http://127.0.0.1:"):
                raise AssertionError(f"no loopback server: {proc.communicate(timeout=2)}")
            yield Browser(url)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.communicate(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.communicate()


@unittest.skipUnless(_LIB and os.name == "posix", "requires native engine-sim-stand and POSIX signals")
class LiveAcceptance(unittest.TestCase):
    def test_map_sensor_readout_and_manual_throttle(self):
        with panel("--air-source", "map") as browser:
            browser.post(ignition_on=True, starter=True, steps=1)
            state = browser.wait(lambda s: not s["busy"] and s["t_us"] == 100)
            self.assertEqual(state["frame"]["air_source"], "map")
            self.assertAlmostEqual(state["frame"]["map_sensor"], 101.325, delta=.012)
            self.assertAlmostEqual(state["frame"]["map_v"], 4.819, delta=.002)
            browser.post(throttle=.137, steps=100)
            state = browser.wait(lambda s: not s["busy"] and s["t_us"] == 10_100)
            self.assertEqual(state["inputs"]["throttle"], .137)
            self.assertFalse(state["frame"]["sensor_fault"])

    def test_manual_steps_crank_run_cut_and_rekey(self):
        with panel() as browser:
            state = browser.get()
            self.assertEqual(state["t_us"], 0)
            self.assertFalse(state["running"])
            with self.assertRaises(HTTPError) as blocked:
                browser.post(authorized=False, running=True)
            self.assertEqual(blocked.exception.code, 403)
            with self.assertRaises(HTTPError) as malformed:
                browser.post(steps=1, load_nm=-1)
            self.assertEqual(malformed.exception.code, 400)
            self.assertEqual(browser.get()["t_us"], 0)

            browser.post(steps=1)
            state = browser.wait(lambda s: not s["busy"] and s["t_us"] == 100)
            self.assertEqual(state["frame"]["rpm"], 0)
            browser.post(ignition_on=True, starter=True, speed=25, steps=15_000)
            state = browser.wait(lambda s: not s["busy"] and s["t_us"] == 1_500_100)
            self.assertTrue(state["frame"]["sync"])
            self.assertTrue(state["frame"]["pump"])

            browser.post(starter=False, load_nm=7, steps=15_000)
            state = browser.wait(lambda s: not s["busy"] and s["t_us"] == 3_000_100)
            self.assertFalse(state["frame"]["starter"])
            self.assertGreater(state["frame"]["rpm"], 450)
            self.assertEqual(state["frame"]["load_nm"], 7)
            self.assertEqual(state["audio"], [])
            fuel = state["frame"]["fuel_mg"]
            self.assertGreater(fuel, 0)

            browser.post(fuel=False, steps=20_000)
            state = browser.wait(lambda s: not s["busy"] and s["t_us"] == 5_000_100)
            self.assertEqual(state["frame"]["fuel_mg"], fuel)
            self.assertLess(state["frame"]["rpm"], 1)
            self.assertFalse(state["frame"]["sync"])
            self.assertEqual(state["frame"]["injectors"], 0)

            browser.post(ignition_on=False, steps=1)
            self.assertFalse(browser.wait(lambda s: s["t_us"] == 5_000_200)["frame"]["pump"])
            browser.post(ignition_on=True, steps=1)
            self.assertTrue(browser.wait(lambda s: s["t_us"] == 5_000_300)["frame"]["pump"])

    def test_scripted_trace_matches_demo_with_active_viewer_and_pause(self):
        assert _LIB is not None
        with tempfile.TemporaryDirectory() as tmp:
            expected, actual = (Path(tmp) / name for name in ("demo.csv", "live.csv"))
            demo("--native", _LIB, "--trace", str(expected))
            with panel("--scripted", "--trace", str(actual)) as browser:
                with self.assertRaises(HTTPError) as rejected:
                    browser.post(starter=False)
                self.assertEqual(rejected.exception.code, 400)
                browser.post(running=True, speed=50)
                browser.wait(lambda s: s["t_us"] >= 100_000)
                browser.post(running=False)
                stopped = browser.wait(lambda s: not s["busy"] and not s["running"])
                time.sleep(0.06)
                self.assertEqual(browser.get()["t_us"], stopped["t_us"])
                self.assertEqual(browser.get(audio_after=0)["audio"], [])
                browser.post(running=True, speed=100)
                cursor = 0
                pcm_heard = signals_seen = False
                epoch_deadline = time.monotonic() + 30
                while time.monotonic() < epoch_deadline:
                    frame = browser.get(audio_after=cursor)
                    if frame["error"]:
                        self.fail(frame["error"])
                    self.assertLessEqual(len(frame["audio"]), 4)
                    self.assertLessEqual(len(frame["waveform"]), 2002)
                    for seq, block in frame["audio"]:
                        self.assertGreater(seq, cursor)
                        cursor = seq
                        decoded = base64.b64decode(block, validate=True)
                        self.assertLessEqual(abs(len(decoded) // 2 - 1764), 1)
                        pcm_heard |= any(decoded)
                    # A history point with a real coil or injector output.
                    signals_seen |= any(mask & ~3 for _, mask in frame["waveform"])
                    if frame["done"]:
                        break
                    time.sleep(0.025)
                else:
                    self.fail("scripted run did not finish")
                self.assertTrue(pcm_heard and signals_seen)
                self.assertEqual(frame["t_us"], 5_000_000)
                self.assertFalse(frame["audio_ready"])
                self.assertEqual(expected.read_bytes(), actual.read_bytes())


if __name__ == "__main__":
    unittest.main()
