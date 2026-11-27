#!/usr/bin/env python3
"""Read-only live telemetry viewer for the Crawling Bot student project.

Examples (run from the repository root):
    python tools/robot_visualizer.py --demo
    python tools/robot_visualizer.py --tcp
    python tools/robot_visualizer.py --serial auto
    python tools/robot_visualizer.py --serial /dev/ttyACM0 --rate 10 --theme dark

The live reader uses the public ``crawlingbot.Robot`` client. It requests
STREAM telemetry but has no actuator controls.
"""
from __future__ import annotations

import argparse
import math
import queue
import threading
import time
from collections import deque
from types import SimpleNamespace
from typing import Any


THEMES = {
    "light": {
        "page": "#f9f9f9",
        "surface": "#ffffff",
        "primary": "#191919",
        "secondary": "#666666",
        "grid": "#e7e7e7",
        "baseline": "#c2c2c2",
        "border": "#d8d8d8",
        "good": "#0aac23",
        "warning": "#fbb315",
        "critical": "#dc3c3d",
        "series": ("#257de0", "#f47230", "#00b894"),
    },
    "dark": {
        "page": "#0b0b0b",
        "surface": "#191919",
        "primary": "#efefef",
        "secondary": "#9c9c9c",
        "grid": "#303030",
        "baseline": "#474747",
        "border": "#474747",
        "good": "#0aac23",
        "warning": "#fbb315",
        "critical": "#dc3c3d",
        "series": ("#338ced", "#e76624", "#00a888"),
    },
}

SERIES_LABELS = (
    ("Roll", "Pitch", "Yaw"),
    ("Body X", "Body Y", "Body Z"),
    ("Body X", "Body Y", "Body Z"),
)


def _fmt(value: Any, digits: int = 2) -> str:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return "—"
    return f"{number:+.{digits}f}" if math.isfinite(number) else "—"


class _EventReader:
    """Bounded event queue shared by the transport thread and GUI thread."""

    def __init__(self, rate: int) -> None:
        self.rate = rate
        self.events: queue.Queue[tuple[str, Any]] = queue.Queue(maxsize=2000)
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None

    def _emit(self, event: tuple[str, Any]) -> None:
        try:
            self.events.put_nowait(event)
        except queue.Full:
            # Keep the most recent telemetry; never let a slow redraw grow memory.
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            try:
                self.events.put_nowait(event)
            except queue.Full:
                pass

    def start(self) -> None:
        self.thread = threading.Thread(target=self._run, name="robot-telemetry", daemon=True)
        self.thread.start()

    def _run(self) -> None:
        raise NotImplementedError

    def stop(self) -> None:
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.5)


class LiveReader(_EventReader):
    """Connect with the reference client and yield typed frames."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(args.rate)
        self.args = args
        self.robot = None

    def _open_robot(self):
        from crawlingbot import Robot, list_serial_ports

        if self.args.serial is None:
            return Robot.tcp(self.args.host, self.args.port)

        port = self.args.serial
        if port == "auto":
            found = list_serial_ports()
            if len(found) == 1:
                port = found[0]
            elif not found:
                raise RuntimeError("No serial ports found; check the cable and install the serial extra.")
            else:
                choices = ", ".join(found)
                raise RuntimeError(f"More than one serial port found ({choices}); pass --serial PORT.")
        return Robot.serial(port, baud=self.args.baud)

    def _run(self) -> None:
        robot = None
        try:
            robot = self._open_robot()
            self.robot = robot
            if self.stop_event.is_set():
                return

            identity = robot.id_info()
            snapshot = robot.snapshot()
            self._emit(("status", {
                "mode": "LIVE",
                "description": robot.description,
                "robot_id": identity.get("id", "?"),
                "ssid": identity.get("ssid", ""),
                "calibrated": snapshot.calibrated,
                "imu_rate_hz": snapshot.rate_hz,
                "snapshot": snapshot,
            }))

            # frames() owns STREAM setup/cleanup and parses IMU events into typed
            # ImuFrame records; this tool never parses protocol text itself.
            frames = robot.frames(hz=self.rate)
            try:
                for frame in frames:
                    if self.stop_event.is_set():
                        break
                    self._emit(("frame", frame))
            finally:
                frames.close()
        except Exception as exc:  # surface connection/protocol errors in the window
            if not self.stop_event.is_set():
                self._emit(("error", f"{type(exc).__name__}: {exc}"))
        finally:
            if robot is not None:
                robot.close()
            self.robot = None
            self._emit(("ended", None))

    def stop(self) -> None:
        self.stop_event.set()
        if self.thread is None:
            return

        # Let frames() observe the stop flag and send STREAM 0 before closing the
        # connection (important for serial, where the stream setting persists).
        self.thread.join(timeout=max(2.0, 2.0 / self.rate))
        if self.thread.is_alive() and self.robot is not None:
            # If the link is stalled, closing the transport is the last-resort
            # way to unblock its read. The reader is a daemon as a final safeguard.
            self.robot.close()
            self.thread.join(timeout=1.0)


class DemoReader(_EventReader):
    """Generate synthetic, clearly labelled data so students can try the UI."""

    def _run(self) -> None:
        start = time.monotonic()
        self._emit(("status", {
            "mode": "DEMO",
            "description": "synthetic data — no robot connected",
            "robot_id": "demo",
            "ssid": "",
            "calibrated": None,
            "imu_rate_hz": 200.0,
            "snapshot": None,
        }))
        period = 1.0 / self.rate
        while not self.stop_event.is_set():
            t = time.monotonic() - start
            roll = 8.0 * math.sin(0.8 * t)
            pitch = 5.0 * math.sin(0.55 * t + 0.7)
            yaw = 24.0 * math.sin(0.18 * t)
            frame = SimpleNamespace(
                timestamp_ms=int(t * 1000),
                roll=roll,
                pitch=pitch,
                yaw=yaw,
                linear_accel=(0.35 * math.sin(t), 0.22 * math.cos(0.7 * t), 0.12 * math.sin(1.4 * t)),
                gyro=(6.4 * math.cos(0.8 * t), 2.75 * math.cos(0.55 * t + 0.7), 4.32 * math.cos(0.18 * t)),
                still=False,
            )
            self._emit(("frame", frame))
            self.stop_event.wait(period)

    def stop(self) -> None:
        super().stop()


class Visualizer:
    def __init__(self, reader: _EventReader, args: argparse.Namespace) -> None:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation

        self.plt = plt
        self.reader = reader
        self.args = args
        self.theme = THEMES[args.theme]
        self.window_s = args.window
        self.paused = False
        self.status: dict[str, Any] | None = None
        self.error: str | None = None
        self.latest = None
        self.history: deque[Any] = deque(maxlen=max(100, int(120 * args.rate)))
        self.received_at: deque[float] = deque(maxlen=30)
        self.times: list[float] = []
        self.series_values: list[list[list[float]]] = [[], [], []]
        self._first_timestamp: int | None = None
        self.hover_panel: int | None = None
        self.hover_time: float | None = None

        palette = self.theme
        plt.rcParams.update({
            "font.family": "sans-serif",
            "font.size": 9,
            "axes.titlesize": 10,
            "axes.titleweight": "bold",
            "axes.labelsize": 8,
            "xtick.labelsize": 8,
            "ytick.labelsize": 8,
            "text.color": palette["primary"],
            "axes.labelcolor": palette["secondary"],
            "xtick.color": palette["secondary"],
            "ytick.color": palette["secondary"],
            "figure.facecolor": palette["page"],
            "axes.facecolor": palette["surface"],
            "savefig.facecolor": palette["page"],
        })

        self.fig, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 8.8))
        self.axes = list(axes)
        self.fig.canvas.manager.set_window_title("Crawling Bot — live visualizer")
        self.fig.suptitle("Crawling Bot · Live telemetry (read-only)", x=0.04, y=0.985,
                          ha="left", fontsize=14, fontweight="bold", color=palette["primary"])
        self.status_dot = self.fig.text(0.02, 0.955, "●", ha="left", va="center",
                                        color=palette["warning"], fontsize=9)
        self.status_artist = self.fig.text(0.04, 0.955, "Connecting…", ha="left", va="center",
                                           color=palette["secondary"], fontsize=9)
        self.mode_artist = self.fig.text(0.96, 0.955, "", ha="right", va="center",
                                         color=palette["secondary"], fontsize=9)
        self.control_artist = self.fig.text(
            0.04, 0.925, "Window: 20 s  ·  Space: pause display  ·  [ / ]: time window  ·  Q: quit",
            ha="left", va="center", color=palette["secondary"], fontsize=8,
        )

        self.lines = []
        self.crosshairs = []
        self.hover_texts = []
        chart_titles = (
            ("Attitude", "degrees"),
            ("Linear acceleration (gravity removed)", "m/s²"),
            ("Gyroscope", "degrees/s"),
        )
        for index, (ax, (title, unit)) in enumerate(zip(self.axes, chart_titles)):
            ax.set_title(title, loc="left", color=palette["primary"], pad=7)
            ax.set_ylabel(unit, color=palette["secondary"])
            ax.grid(axis="y", color=palette["grid"], linewidth=0.7, linestyle="-")
            ax.axhline(0, color=palette["baseline"], linewidth=0.8, zorder=0)
            for side in ("top", "right"):
                ax.spines[side].set_visible(False)
            for side in ("left", "bottom"):
                ax.spines[side].set_color(palette["baseline"])
                ax.spines[side].set_linewidth(0.7)
            ax.tick_params(length=3, width=0.6)
            panel_lines = []
            for color, label in zip(palette["series"], SERIES_LABELS[index]):
                (line,) = ax.plot([], [], color=color, linewidth=1.8, label=label,
                                  solid_capstyle="round")
                panel_lines.append(line)
            ax.legend(loc="upper left", ncol=3, frameon=False, fontsize=8,
                      handlelength=1.7, columnspacing=1.5)
            crosshair = ax.axvline(0, color=palette["secondary"], linewidth=0.8,
                                   alpha=0.75, visible=False, zorder=4)
            tooltip = ax.text(0.985, 0.93, "", transform=ax.transAxes, ha="right", va="top",
                              fontsize=8, color=palette["primary"], visible=False,
                              bbox={"boxstyle": "round,pad=0.35", "facecolor": palette["surface"],
                                    "edgecolor": palette["border"], "linewidth": 0.7, "alpha": 0.96},
                              zorder=5)
            self.lines.append(panel_lines)
            self.crosshairs.append(crosshair)
            self.hover_texts.append(tooltip)

        self.axes[-1].set_xlabel("Elapsed time (s)", color=palette["secondary"])
        self.fig.subplots_adjust(left=0.095, right=0.975, top=0.89, bottom=0.225, hspace=0.46)

        self.table_ax = self.fig.add_axes([0.04, 0.035, 0.92, 0.155])
        self.table_ax.set_axis_off()
        self.latest_table = self.table_ax.table(
            cellText=[
                ["Attitude (deg)", "Roll —", "Pitch —", "Yaw —"],
                ["Linear accel (m/s²)", "X —", "Y —", "Z —"],
                ["Gyroscope (deg/s)", "X —", "Y —", "Z —"],
            ],
            colLabels=["Latest sample", "Channel 1", "Channel 2", "Channel 3"],
            cellLoc="center", colLoc="center", loc="center",
            colWidths=[0.25, 0.25, 0.25, 0.25],
        )
        self.latest_table.auto_set_font_size(False)
        self.latest_table.set_fontsize(8)
        self.latest_table.scale(1, 1.25)
        for (row, _col), cell in self.latest_table.get_celld().items():
            cell.set_facecolor(palette["surface"])
            cell.set_edgecolor(palette["grid"])
            cell.set_linewidth(0.6)
            cell.get_text().set_color(palette["secondary"] if row == 0 else palette["primary"])

        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.fig.canvas.mpl_connect("motion_notify_event", self._on_motion)
        self.fig.canvas.mpl_connect("figure_leave_event", self._on_leave)
        self.animation = FuncAnimation(
            self.fig, self._update, interval=1000 / args.fps,
            blit=False, cache_frame_data=False,
        )

    def _on_key(self, event) -> None:
        if event.key == " ":
            self.paused = not self.paused
            label = "PAUSED (display only; telemetry continues)" if self.paused else "LIVE"
            self.mode_artist.set_text(label)
        elif event.key == "[":
            self.window_s = max(5.0, self.window_s - 5.0)
        elif event.key == "]":
            self.window_s = min(120.0, self.window_s + 5.0)
        elif event.key in ("q", "escape"):
            self.plt.close(self.fig)
        self.control_artist.set_text(
            f"Window: {self.window_s:g} s  ·  Space: pause display  ·  [ / ]: time window  ·  Q: quit"
        )
        self.fig.canvas.draw_idle()

    def _on_motion(self, event) -> None:
        if event.inaxes not in self.axes or event.xdata is None or not self.times:
            self._hide_hover()
            return
        panel = self.axes.index(event.inaxes)
        selected_time = self._render_hover(panel, event.xdata)
        self.hover_panel = panel
        self.hover_time = selected_time

    def _render_hover(self, panel: int, target_time: float) -> float:
        index = min(range(len(self.times)), key=lambda i: abs(self.times[i] - target_time))
        x = self.times[index]
        for crosshair in self.crosshairs:
            crosshair.set_xdata([x, x])
            crosshair.set_visible(True)
        for i, text in enumerate(self.hover_texts):
            if i == panel:
                values = self.series_values[i]
                lines = [f"t = {x:.2f} s"]
                for label, series in zip(SERIES_LABELS[i], values):
                    unit = "°" if i == 0 else ("m/s²" if i == 1 else "°/s")
                    lines.append(f"{label}: {_fmt(series[index])} {unit}")
                text.set_text("\n".join(lines))
                text.set_visible(True)
            else:
                text.set_visible(False)
        self.fig.canvas.draw_idle()
        return x

    def _on_leave(self, _event) -> None:
        self._hide_hover()

    def _hide_hover(self) -> None:
        self.hover_panel = None
        self.hover_time = None
        for artist in (*self.crosshairs, *self.hover_texts):
            artist.set_visible(False)
        if hasattr(self, "fig"):
            self.fig.canvas.draw_idle()

    def _drain_events(self) -> None:
        while True:
            try:
                kind, payload = self.reader.events.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                self.status = payload
                self.error = None
            elif kind == "error":
                self.error = str(payload)
            elif kind == "frame":
                self.history.append(payload)
                self.latest = payload
                self.received_at.append(time.monotonic())
            elif kind == "ended" and self.status and self.status.get("mode") == "LIVE":
                if not self.reader.stop_event.is_set() and self.error is None:
                    self.error = "Telemetry reader stopped. Close and reconnect to try again."

    def _status_text(self) -> tuple[str, str]:
        if self.error:
            return f"Connection error · {self.error}", self.theme["critical"]
        if not self.status:
            return "Connecting to robot…", self.theme["warning"]

        mode = self.status["mode"]
        if mode == "DEMO":
            text = "DEMO · synthetic data only · no robot connected"
            color = self.theme["warning"]
        else:
            calibrated = self.status.get("calibrated")
            if calibrated:
                cal_text, color = "calibrated: yes", self.theme["good"]
            else:
                cal_text, color = "calibrated: NO — ask instructor before motion", self.theme["critical"]
            imu_rate = self.status.get("imu_rate_hz", 0.0)
            rx_rate = 0.0
            if len(self.received_at) >= 2:
                elapsed = self.received_at[-1] - self.received_at[0]
                if elapsed > 0:
                    rx_rate = (len(self.received_at) - 1) / elapsed
            still = "unknown" if self.latest is None else ("yes" if self.latest.still else "no")
            text = (
                f"LIVE · {self.status.get('description', 'robot')} · id {self.status.get('robot_id', '?')}"
                f" · {cal_text} · IMU {_fmt(imu_rate, 0)} Hz · RX {rx_rate:.1f} Hz · still {still}"
            )
        return text, color

    def _set_table(self) -> None:
        if self.latest is None:
            return
        frame = self.latest
        rows = (
            ["Attitude (deg)", f"Roll {_fmt(frame.roll)}", f"Pitch {_fmt(frame.pitch)}", f"Yaw {_fmt(frame.yaw)}"],
            ["Linear accel (m/s²)", *(f"{axis} {_fmt(value, 3)}" for axis, value in zip("XYZ", frame.linear_accel))],
            ["Gyroscope (deg/s)", *(f"{axis} {_fmt(value)}" for axis, value in zip("XYZ", frame.gyro))],
        )
        for row_index, row in enumerate(rows, start=1):
            for col_index, value in enumerate(row):
                self.latest_table[(row_index, col_index)].get_text().set_text(value)

    def _update(self, _frame_number: int):
        self._drain_events()
        text, color = self._status_text()
        self.status_artist.set_text(text)
        self.status_artist.set_color(self.theme["secondary"])
        self.status_dot.set_color(color)
        self.mode_artist.set_text("PAUSED (display only; telemetry continues)" if self.paused else "")
        self.mode_artist.set_color(self.theme["secondary"])
        self._set_table()

        if not self.paused and self.history:
            samples = list(self.history)
            first = samples[0].timestamp_ms if self._first_timestamp is None else self._first_timestamp
            self._first_timestamp = first
            xs = [(sample.timestamp_ms - first) / 1000.0 for sample in samples]
            self.times = xs
            self.series_values = [
                [[sample.roll for sample in samples], [sample.pitch for sample in samples], [sample.yaw for sample in samples]],
                [[sample.linear_accel[i] for sample in samples] for i in range(3)],
                [[sample.gyro[i] for sample in samples] for i in range(3)],
            ]
            latest_t = xs[-1]
            left = max(xs[0], latest_t - self.window_s)
            right = max(latest_t + 0.2, left + 1.0)

            for panel, (ax, lines, values) in enumerate(zip(self.axes, self.lines, self.series_values)):
                for line, series in zip(lines, values):
                    line.set_data(xs, series)
                finite = [value for series in values for value in series if math.isfinite(float(value))]
                if finite:
                    low, high = min(0.0, min(finite)), max(0.0, max(finite))
                    span = max(high - low, (10.0, 0.5, 30.0)[panel])
                    pad = 0.08 * span
                    ax.set_ylim(low - pad, high + pad)
                ax.set_xlim(left, right)
            if self.hover_panel is not None and self.hover_time is not None:
                if left <= self.hover_time <= right:
                    self.hover_time = self._render_hover(self.hover_panel, self.hover_time)
                else:
                    self._hide_hover()
        return ()

    def show(self) -> None:
        self.plt.show()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Read-only live telemetry viewer using the crawlingbot client")
    connection = parser.add_argument_group("connection")
    connection.add_argument("--tcp", action="store_true", help="use TCP (default transport)")
    connection.add_argument("--serial", nargs="?", const="auto", metavar="PORT",
                            help="use USB serial; pass a port or use 'auto' when only one is connected")
    connection.add_argument("--host", default="192.168.4.1", help="robot IP for TCP")
    connection.add_argument("--port", type=int, default=4242, help="robot TCP port")
    connection.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    connection.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    connection.add_argument("--demo", action="store_true", help="show synthetic data without connecting to a robot")

    view = parser.add_argument_group("view")
    view.add_argument("--rate", type=int, default=10, help="requested telemetry rate in Hz (1–50; default 10)")
    view.add_argument("--window", type=float, default=20.0, help="visible time window in seconds (5–120)")
    view.add_argument("--fps", type=int, default=15, help="screen refresh rate")
    view.add_argument("--theme", choices=("light", "dark"), default="light", help="explicit chart theme")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.list_ports:
        from crawlingbot import list_serial_ports
        ports = list_serial_ports()
        if ports:
            print("\n".join(ports))
        else:
            print("No serial ports found. Check the cable and confirm crawlingbot[serial] is installed.")
        return 0

    if args.tcp and args.serial is not None:
        parser.error("choose either --tcp or --serial, not both")
    if args.demo and (args.tcp or args.serial is not None):
        parser.error("--demo cannot be combined with --tcp or --serial")
    if not 1 <= args.rate <= 50:
        parser.error("--rate must be between 1 and 50 Hz")
    if not 5 <= args.window <= 120:
        parser.error("--window must be between 5 and 120 seconds")
    if not 1 <= args.fps <= 60:
        parser.error("--fps must be between 1 and 60")

    reader: _EventReader = DemoReader(args.rate) if args.demo else LiveReader(args)
    reader.start()
    try:
        Visualizer(reader, args).show()
    finally:
        reader.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
