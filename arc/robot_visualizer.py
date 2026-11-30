#!/usr/bin/env python3
"""Crawling Bot dashboard, backed by the public ``crawlingbot`` Python client.

Run from the student-project root:
    python tools/robot_visualizer.py --demo
    python tools/robot_visualizer.py --tcp
    python tools/robot_visualizer.py --serial auto
    python tools/robot_visualizer.py --replay data/raw/robot_2026-01-01.csv

Live telemetry is read as typed ``ImuFrame`` objects. The dashboard offers
commands, but physical motion and maintenance commands are disabled unless the
operator explicitly enables them with the documented safety options.
"""
from __future__ import annotations

import argparse
import queue
import sys
from pathlib import Path

# Support both `python tools/robot_visualizer.py` and module execution.
sys.path.insert(0, str(Path(__file__).resolve().parent))

from arc.robot_viewer.app import App  # noqa: E402
from arc.robot_viewer.config import Config  # noqa: E402
from arc.robot_viewer.library_source import LibrarySource  # noqa: E402
from arc.robot_viewer.logging_sink import Logger  # noqa: E402
from arc.robot_viewer.sources import (  # noqa: E402
    DemoSource,
    ReplaySource,
    find_serial_port,
    list_serial_ports,
)
from arc.robot_viewer.telemetry import LineParser  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Crawling Bot live dashboard (crawlingbot client; charts, health and command console)"
    )
    connection = parser.add_argument_group("connection")
    connection.add_argument("--tcp", action="store_true", help="use TCP (the default transport)")
    connection.add_argument("--serial", nargs="?", const="auto", metavar="PORT",
                            help="use USB serial; pass a port or 'auto' to find a likely ESP32 port")
    connection.add_argument("--host", default="192.168.4.1", help="robot IP for TCP")
    connection.add_argument("--tcp-port", type=int, default=4242, help="robot TCP port")
    connection.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    connection.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    connection.add_argument("--demo", action="store_true", help="synthetic robot data; no hardware")
    connection.add_argument("--replay", metavar="CSV", help="replay a viewer/firmware telemetry CSV")
    connection.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier")

    view = parser.add_argument_group("view and capture")
    view.add_argument("--fps", type=int, default=20, help="display refresh rate")
    view.add_argument("--window", type=float, default=20.0, help="initial time window in seconds")
    view.add_argument("--preset", choices=("overview", "detail", "auto"), default="overview")
    view.add_argument("--stream-hz", type=int, default=10,
                      help="requested stream rate, 0–50 Hz (default 10; 0 leaves stream off)")
    view.add_argument("--log", action="store_true", help="save the full telemetry stream and event sidecar")
    view.add_argument("--log-dir", default="data/raw", help="directory for saved logs")
    view.add_argument("--no-blit", action="store_true", help="use full redraws if the window glitches")
    view.add_argument("--theme", choices=("light", "dark"), default="light", help="explicit chart theme")

    safety = parser.add_argument_group("explicitly gated controls")
    safety.add_argument("--enable-actuation", action="store_true",
                         help="enable ACT/PARK controls (requires robot-specific down/up limits)")
    safety.add_argument("--down-limits", nargs=2, type=int, metavar=("MIN", "MAX"),
                        help="instructor-approved down-leg target limits in degrees")
    safety.add_argument("--up-limits", nargs=2, type=int, metavar=("MIN", "MAX"),
                        help="instructor-approved up-leg target limits in degrees")
    safety.add_argument("--enable-maintenance", action="store_true",
                         help="enable CAL and SETID (instructor operation only)")
    return parser


def _valid_limits(parser: argparse.ArgumentParser, name: str, limits: list[int] | None) -> tuple[int, int]:
    if limits is None:
        return (0, 180)
    low, high = limits
    if not 0 <= low < high <= 180:
        parser.error(f"{name} must satisfy 0 <= MIN < MAX <= 180")
    return low, high


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.list_ports:
        ports = list_serial_ports()
        guess = find_serial_port()
        if not ports:
            print("No serial ports found. Install the project requirements and check the USB cable.")
        for port in ports:
            print(f"{port}{'  <- likely robot' if port == guess else ''}")
        return 0

    if args.tcp and args.serial is not None:
        parser.error("choose either --tcp or --serial, not both")
    if args.demo and (args.tcp or args.serial is not None or args.replay or args.enable_actuation or args.enable_maintenance):
        parser.error("--demo cannot be combined with live connection/control options")
    if args.replay and (args.tcp or args.serial is not None or args.enable_actuation or args.enable_maintenance):
        parser.error("replay is read-only and cannot be combined with live connection/control options")
    if args.enable_actuation and (args.down_limits is None or args.up_limits is None):
        parser.error("--enable-actuation requires both --down-limits and --up-limits")
    if not args.enable_actuation and (args.down_limits is not None or args.up_limits is not None):
        parser.error("supply servo limits only together with --enable-actuation")
    if not 0 <= args.stream_hz <= 50:
        parser.error("--stream-hz must be between 0 and 50")
    if args.fps < 1 or args.window <= 0 or args.speed <= 0:
        parser.error("--fps, --window, and --speed must be positive")

    down_limits = _valid_limits(parser, "--down-limits", args.down_limits)
    up_limits = _valid_limits(parser, "--up-limits", args.up_limits)
    cfg = Config()
    cfg.transport = "serial" if args.serial is not None else "tcp"
    cfg.port = args.serial or "auto"
    cfg.host, cfg.tcp_port, cfg.baud = args.host, args.tcp_port, args.baud
    cfg.fps = args.fps
    cfg.window_steps = tuple(sorted(set(cfg.window_steps) | {args.window}))
    cfg.window_index = cfg.window_steps.index(args.window)
    cfg.preset = args.preset
    cfg.auto_stream = False  # LibrarySource owns STREAM through Robot.frames().
    cfg.auto_stream_hz = args.stream_hz
    cfg.log, cfg.log_dir = args.log, args.log_dir
    cfg.use_blit = not args.no_blit
    cfg.theme = args.theme
    cfg.allow_actuation = args.enable_actuation
    cfg.allow_maintenance = args.enable_maintenance
    cfg.down_limits, cfg.up_limits = down_limits, up_limits

    out = queue.SimpleQueue()
    line_parser = LineParser(cfg.line_prefix)
    if args.demo:
        source, mode = DemoSource(out, line_parser, cfg), "DEMO"
    elif args.replay:
        source, mode = ReplaySource(out, line_parser, cfg, args.replay, speed=args.speed), "REPLAY"
    else:
        source, mode = LibrarySource(out, line_parser, cfg), "LIVE"

    logger = Logger(cfg.log_dir, cfg.line_prefix) if cfg.log and mode != "REPLAY" else None
    app = App(cfg, source, out, logger, mode)
    source.start()
    app.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
