from __future__ import annotations

import queue
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

from robot_viewer.config import Config
from robot_viewer.library_source import LibrarySource
from robot_viewer.sources import LineParser
from robot_viewer.telemetry import CH, DEFAULT_FIELDS, N_CH


class LibrarySourceTests(unittest.TestCase):
    def test_frame_mapping_preserves_missing_as_nan_and_uses_typed_values(self):
        frame = SimpleNamespace(
            timestamp_ms=1234,
            values={"t_ms": 1234, "dt": 0.01, "ax": 1.25, "still": 1.0},
        )
        row = LibrarySource.frame_to_row(frame)

        self.assertAlmostEqual(row[CH["t"]], 1.234)
        self.assertAlmostEqual(row[CH["ax"]], 1.25)
        self.assertEqual(row[CH["still"]], 1.0)
        self.assertTrue(np.isnan(row[CH["magx"]]))
        self.assertTrue(np.isnan(row[CH["speed"]]))
        self.assertEqual(len(DEFAULT_FIELDS), 50)
        self.assertEqual(row.shape, (N_CH,))

    def test_live_source_uses_client_commands_and_stream_generator_on_one_thread(self):
        fake_client = types.ModuleType("crawlingbot")

        class RobotError(Exception):
            pass

        class FakeRobot:
            instance = None

            def __init__(self, log=None):
                self.log = log
                self.owner = threading.get_ident()
                self.closed = False
                self.stream_rate = 0
                self.commands = []
                FakeRobot.instance = self

            @classmethod
            def tcp(cls, _host, _port, log=None):
                return cls(log=log)

            @classmethod
            def serial(cls, _port, baud=115200, log=None):
                return cls(log=log)

            @property
            def description(self):
                return "tcp://fake-robot"

            def _check_thread(self):
                if threading.get_ident() != self.owner:
                    raise AssertionError("Robot API was called from multiple threads")

            def _log(self, line):
                if self.log:
                    self.log(line)

            def ping(self):
                self._check_thread()
                self.commands.append("PING")
                self._log("<- OK PONG 1234")
                return 1234

            def id_info(self):
                self._check_thread()
                self.commands.append("ID")
                self._log("<- OK id=1 ssid=ESP32-AP-1 ip=192.168.4.1")
                return {"id": "1", "ssid": "ESP32-AP-1", "ip": "192.168.4.1"}

            def snapshot(self):
                self._check_thread()
                self.commands.append("GET")
                self._log("<- OK SNAP,id=1,cal=1")
                return SimpleNamespace(
                    calibrated=True, rate_hz=199.0, down=90, down_target=90,
                    up=90, up_target=90, servo_moving=False,
                )

            def act(self, down, up):
                self._check_thread()
                self.commands.append(f"ACT {down} {up}")
                self._log(f"<- OK ACT d={down} u={up}")
                return down, up

            def stream(self, hz):
                self._check_thread()
                self.stream_rate = hz
                self.commands.append(f"STREAM {hz}")
                self._log(f"<- OK stream={hz}")
                return hz

            def frames(self, hz=10, count=None, duration=None):
                self._check_thread()

                def generate():
                    self.stream(hz)
                    index = 0
                    try:
                        while not self.closed and (count is None or index < count):
                            values = {
                                "t_ms": 1000 + index * 10,
                                "dt": 0.01,
                                "ax": 0.0, "ay": 0.0, "az": 9.8,
                                "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                                "still": 1.0, "moving": 0.0,
                            }
                            yield SimpleNamespace(timestamp_ms=1000 + index * 10, values=values)
                            index += 1
                            time.sleep(0.005)
                    finally:
                        self.stream(0)

                return generate()

            def close(self):
                self.closed = True

        fake_client.Robot = FakeRobot
        fake_client.RobotError = RobotError
        fake_client.list_serial_ports = lambda: []

        cfg = Config()
        cfg.transport = "tcp"
        cfg.auto_stream = False
        cfg.auto_stream_hz = 10
        output = queue.SimpleQueue()
        source = LibrarySource(output, LineParser(), cfg)

        with patch.dict(sys.modules, {"crawlingbot": fake_client}):
            source.start()
            deadline = time.monotonic() + 2.0
            while source.rx_rows < 2 and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertGreaterEqual(source.rx_rows, 2)

            self.assertTrue(source.send("PING"))
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                if not output.empty() and output.get_nowait() == "OK PONG 1234":
                    break
                time.sleep(0.01)
            self.assertIn("PING", FakeRobot.instance.commands)

            def wait_for_line(needle):
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline:
                    while not output.empty():
                        item = output.get_nowait()
                        if isinstance(item, str) and needle in item:
                            return item
                    time.sleep(0.01)
                self.fail(f"did not receive {needle!r}")

            # Hardware movement is rejected by default even on a calibrated robot.
            source.send("ACT 90 90")
            self.assertIn("ACT is disabled", wait_for_line("ERR CLIENT,ACT"))
            self.assertFalse(any(command.startswith("ACT ") for command in FakeRobot.instance.commands))

            # Explicit enablement is still constrained to the instructor range.
            cfg.allow_actuation = True
            cfg.down_limits = (80, 100)
            cfg.up_limits = (80, 100)
            source.send("ACT 90 90")
            self.assertIn("OK ACT d=90 u=90", wait_for_line("OK ACT"))
            source.send("ACT 120 90")
            self.assertIn("outside the instructor-approved limits", wait_for_line("ERR CLIENT,ACT"))
            self.assertFalse(any(command == "ACT 120 90" for command in FakeRobot.instance.commands))

            self.assertTrue(source.send("STREAM 0"))
            deadline = time.monotonic() + 1.0
            while source.stream_hz != 0 and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(source.stream_hz, 0)
            source.stop()

        self.assertIsNotNone(source.latest_values)
        self.assertIn("t_ms", source.latest_values)
        self.assertTrue(FakeRobot.instance.closed)


if __name__ == "__main__":
    unittest.main()
