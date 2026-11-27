# Robot visualizer

`robot_visualizer.py` is a small **read-only** live viewer for the student project. It uses `crawlingbot.Robot` and typed `ImuFrame` records; it does not parse serial/TCP protocol lines itself and has no actuator controls. The only command it sends is `STREAM <rate>` to request telemetry. The client turns the stream off when the viewer closes.

Install the project requirements from the repository root, then try the viewer without hardware:

```bash
python tools/robot_visualizer.py --demo
```

Connect to the robot over the default TCP endpoint:

```bash
python tools/robot_visualizer.py --tcp
python tools/robot_visualizer.py --host 192.168.4.1 --port 4242 --rate 10
```

Or use USB serial:

```bash
python tools/robot_visualizer.py --list-ports
python tools/robot_visualizer.py --serial auto       # only if exactly one port is available
python tools/robot_visualizer.py --serial COM5       # Windows example
python tools/robot_visualizer.py --serial /dev/ttyACM0
```

The dashboard shows attitude (roll/pitch/yaw), gravity-removed linear acceleration, gyroscope rate, connection/calibration/stream status, and a table of the latest values. Hover over a chart to inspect all of that chart's series at the nearest sample time.

| Control | Effect |
|---|---|
| `Space` | pause/resume the display; telemetry reception continues |
| `[` / `]` | shrink/enlarge the visible time window |
| `Q` / `Esc` | close the viewer |

Options include `--rate` (1–50 Hz, default 10), `--window` (5–120 s), `--fps`, and `--theme light|dark`. Ten frames per second is enough for observation and keeps the link load modest.

## Safety and interpretation

- The viewer never sends `ACT`, `STOP`, `PARK`, or calibration commands. Use the notebooks and instructor-approved procedures for experiments that move the robot.
- A `calibrated: NO` status means ask the instructor to check the robot; the firmware currently does not enforce calibration as an actuator interlock.
- IMU dead-reckoning estimates drift. Reported leg angles are not encoder feedback. The latest-value table and charts are observations, not ground truth.
- Close other programs using the USB serial port. Use the lab-provided Wi-Fi credentials and connection details.
