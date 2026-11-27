"""Live source adapter built on the public ``crawlingbot`` client.

One worker thread owns the Robot object. It converts typed ``ImuFrame.values``
into the viewer's channel buffer and executes queued UI commands on that same
thread, so commands never race the client's line reader.
"""
from __future__ import annotations

import math
import queue
import time

import numpy as np

from .sources import Source, find_serial_port
from .telemetry import CH, N_CH, LineParser, finish_row, make_colmap


class LibrarySource(Source):
    """Read and control a live robot through ``crawlingbot.Robot`` only."""

    accepts_commands = True

    def __init__(self, out: queue.SimpleQueue, parser: LineParser, cfg) -> None:
        super().__init__(out, parser, cfg)
        self.robot = None
        self.snapshot = None
        self.identity: dict[str, str] = {}
        self.latest_values: dict[str, float] = {}
        self.stream_hz = int(cfg.auto_stream_hz)

    def send(self, command: str) -> bool:
        """Queue a UI command; the reader thread executes it through the client."""
        text = command.strip()
        if not text:
            return False
        self.last_tx = text
        self.tx_count += 1
        self.out_q.put(text)
        return True

    def _log(self, line: str) -> None:
        """Forward client diagnostics/replies to the dashboard's health/console."""
        text = line.strip()
        if text.startswith("<- "):
            text = text[3:]
        # CAL's immediate OK only means the blocking procedure started. Keep the
        # console pending until Robot.calibrate returns its final CALRESULT.
        if text.startswith("OK CAL"):
            return
        if text:
            self.out.put(text)

    def _connect(self):
        from crawlingbot import Robot

        if self.cfg.transport == "tcp":
            return Robot.tcp(self.cfg.host, self.cfg.tcp_port, log=self._log)

        port = self.cfg.port
        if port == "auto":
            port = find_serial_port()
            if not port:
                raise RuntimeError("No likely robot serial port found; use --list-ports or pass --serial PORT")
        return Robot.serial(port, baud=self.cfg.baud, log=self._log)

    @staticmethod
    def frame_to_row(frame) -> np.ndarray:
        """Map present stream keys only; missing columns remain NaN, not zero."""
        values = frame.values
        row = np.full(N_CH, np.nan, dtype=float)
        for name, mapping in zip(values.keys(), make_colmap(tuple(values.keys()))):
            if mapping is None:
                continue
            try:
                value = float(values[name])
            except (TypeError, ValueError):
                continue
            row[mapping[0]] = value * mapping[1]
        if not math.isfinite(row[CH["t"]]):
            row[CH["t"]] = float(frame.timestamp_ms) / 1000.0
        return finish_row(row)

    def _refresh_status(self, robot) -> None:
        self.identity = robot.id_info()
        self.snapshot = robot.snapshot()
        # The library has already parsed these replies. Boot-equivalent facts are
        # emitted for the existing checklist without reading protocol bytes here.
        ssid = self.identity.get("ssid", "unknown")
        ip = self.identity.get("ip", "unknown")
        self.out.put(f"AP SSID:{ssid}")
        self.out.put(f"IP Address:{ip}")
        self.out.put(f"ROBOT,CAL_FLAG,cal={int(self.snapshot.calibrated)}")

    def _publish_frame(self, frame) -> None:
        self.latest_values = dict(frame.values)
        row = self.frame_to_row(frame)
        self.rx_rows += 1
        self.last_rx_at = time.monotonic()
        self.out.put(row)

    def _execute(self, robot, command: str, frames):
        """Execute one known protocol command using its typed client method."""
        from crawlingbot import RobotError

        parts = command.split()
        if not parts:
            return frames
        verb = parts[0].upper()
        try:
            if verb == "PING" and len(parts) == 1:
                robot.ping()
            elif verb == "ID" and len(parts) == 1:
                self.identity = robot.id_info()
            elif verb == "GET" and len(parts) == 1:
                self.snapshot = robot.snapshot()
            elif verb == "SETID" and len(parts) == 2:
                if not self.cfg.allow_maintenance:
                    raise PermissionError("SETID requires --enable-maintenance")
                robot.set_id(int(parts[1]))
                self._refresh_status(robot)
            elif verb == "STREAM" and len(parts) == 2:
                rate = int(parts[1])
                if not 0 <= rate <= 50:
                    raise ValueError("STREAM rate must be 0–50 Hz")
                if rate == 0:
                    self.stream_hz = 0
                    if frames is not None:
                        frames.close()  # frames() sends STREAM 0 and routes its reply
                        frames = None
                    else:
                        robot.stream(0)
                else:
                    self.stream_hz = rate
                    if frames is None:
                        frames = robot.frames(hz=rate)
                        self._publish_frame(next(frames))  # start STREAM before accepting another command
                    else:
                        robot.stream(rate)
            elif verb == "ACT" and len(parts) == 3:
                if not self.cfg.allow_actuation:
                    raise PermissionError("ACT is disabled; configure approved limits and pass --enable-actuation")
                if self.snapshot is None or not self.snapshot.calibrated:
                    raise PermissionError("ACT blocked: robot firmware calibration flag is not ready")
                down, up = int(parts[1]), int(parts[2])
                dmin, dmax = self.cfg.down_limits
                umin, umax = self.cfg.up_limits
                if not dmin <= down <= dmax or not umin <= up <= umax:
                    raise ValueError("ACT target is outside the instructor-approved limits")
                robot.act(down, up)
                self.snapshot = robot.snapshot()
            elif verb == "STOP" and len(parts) == 1:
                robot.stop()
                self.snapshot = robot.snapshot()
            elif verb == "PARK" and len(parts) == 1:
                if not self.cfg.allow_actuation:
                    raise PermissionError("PARK is disabled; pass --enable-actuation with approved limits")
                if 180 not in self.cfg.down_limits or 180 not in self.cfg.up_limits:
                    raise PermissionError("PARK requests 180/180, outside the approved limits")
                robot.park()
                self.snapshot = robot.snapshot()
            elif verb == "CAL" and len(parts) <= 2:
                if not self.cfg.allow_maintenance:
                    raise PermissionError("CAL requires instructor approval and --enable-maintenance")
                target = parts[1].lower() if len(parts) == 2 else "all"
                ok = robot.calibrate(target, on_progress=self._log)
                self.snapshot = robot.snapshot()
                self.out.put(f"CALRESULT,ok={int(ok)},sensors={target}")
            else:
                raise ValueError(f"unsupported command: {command}")
        except RobotError:
            # The client logger has already forwarded the firmware's ERR reply.
            pass
        except Exception as exc:
            # Validation/gating errors do not originate at the robot, so provide
            # a reply-shaped event for the existing command console.
            detail = str(exc).replace("\n", " ").replace(",", ";")
            self.out.put(f"ERR CLIENT,{detail}")
        return frames

    def run(self) -> None:
        while not self.stop_event.is_set():
            robot = None
            frames = None
            try:
                self.state = "connecting through crawlingbot client"
                robot = self._connect()
                self.robot = robot
                self.connected = True
                self.state = robot.description

                robot.ping()
                self._refresh_status(robot)
                self.out.put(
                    f"PROTOCOL,READY,serial={self.cfg.baud},tcp_port={self.cfg.tcp_port},stream_hz=0"
                )

                if self.stream_hz > 0:
                    frames = robot.frames(hz=self.stream_hz)
                    self._publish_frame(next(frames))

                while not self.stop_event.is_set():
                    try:
                        command = self.out_q.get_nowait()
                    except queue.Empty:
                        command = None

                    if command is not None:
                        frames = self._execute(robot, command, frames)
                        continue

                    if frames is None:
                        try:
                            command = self.out_q.get(timeout=0.1)
                        except queue.Empty:
                            continue
                        frames = self._execute(robot, command, frames)
                        continue

                    try:
                        frame = next(frames)
                    except StopIteration:
                        frames = None
                        self.stream_hz = 0
                        continue
                    self._publish_frame(frame)
            except Exception as exc:
                self.connected = False
                self.state = f"client link error: {str(exc)[:60]}"
                if not self.stop_event.is_set():
                    self.out.put(f"ERROR,CLIENT,{str(exc).replace(',', ';')[:100]}")
                    self.stop_event.wait(1.0)
            finally:
                self.connected = False
                if frames is not None:
                    try:
                        frames.close()
                    except Exception:
                        pass
                if robot is not None:
                    robot.close()
                self.robot = None

    def stop(self) -> None:
        self.stop_event.set()
        if self.is_alive():
            self.join(timeout=max(2.0, 2.0 / max(self.stream_hz, 1)))
        if self.is_alive() and self.robot is not None:
            # A stalled iterator may need the transport closed to unblock reads.
            self.robot.close()
            self.join(timeout=1.0)
