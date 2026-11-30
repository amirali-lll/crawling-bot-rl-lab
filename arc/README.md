# Complete robot visualizer

`robot_visualizer.py` is the student project's live reference dashboard. **Live serial/TCP data and live commands go through the supported `crawlingbot.Robot` API.** The viewer consumes typed `ImuFrame.values` and `Snapshot` data; it does not duplicate the firmware's socket parser.

## Run it

From the repository root, after installing `requirements.txt`:

```bash
python tools/robot_visualizer.py --demo
python tools/robot_visualizer.py --tcp
python tools/robot_visualizer.py --host 192.168.4.1 --tcp-port 4242 --stream-hz 10
python tools/robot_visualizer.py --list-ports
python tools/robot_visualizer.py --serial auto
python tools/robot_visualizer.py --serial /dev/ttyACM0
python tools/robot_visualizer.py --replay data/raw/robot_YYYY-MM-DD_HH-MM-SS.csv
```

`--demo` uses synthetic data and has no live connection or active controls. `--replay` reads a CSV from a visualizer log or firmware stream. `--serial auto` uses the likely USB robot port when one can be identified; pass a port explicitly if the machine has multiple USB devices.

## What the dashboard shows

The left side combines the live signals into six time-series panels:

1. **Linear acceleration:** gravity-compensated, unfiltered and 7.5 Hz filtered values for all body axes.
2. **Gyroscope:** unfiltered calibrated/bias-corrected rates and filtered diagnostic rates.
3. **Attitude and drift:** roll/pitch, gyro-only shadow, and their drift; yaw is shown in the heading/summary instruments.
4. **State:** still, moving, diagnostic trust, and whether a stillness check is failing.
5. **Velocity:** `vx/vy/vz` and derived speed from firmware inertial dead reckoning.
6. **Bias:** calibration gyro bias (`gb*`) and estimator integral bias (`eb*`), which are different quantities.

The instrument area adds a 3D orientation estimate, a mounting-derived magnetic heading dial, a relative dead-reckoned path, the firmware/telemetry checklist, and a live summary of accelerometer, magnetometer, estimator, calibration, rate, and modeled servo values. Press **`i`** to open/close a separate field-inspector window. It lists every field from the current `ImuFrame.values` schema with units/meaning; missing fields show `n/a` rather than being interpreted as zero.

Hover any time-series panel for a crosshair and a tooltip containing all series in that panel at the nearest sample. The summary and full field table remain available without hovering.

## Display controls

| Key | Effect |
|---|---|
| `Space` | pause/resume drawing; telemetry collection continues |
| `[` / `]` | shorter/longer time window |
| `m` | cycle overview/detail/auto Y-range presets |
| `z` | re-zero the *displayed relative path* at the current dead-reckoned estimate |
| `i` | open/close the complete stream-field table |
| `Q` / `Esc` | close the window |

Options: `--stream-hz` (default 10, allowed 0–50), `--window`, `--fps`, `--preset`, `--theme light|dark`, `--log`, `--log-dir`, and `--no-blit`. Firmware IMU sample rate, requested stream rate, received host rate (`rx`), and UI draw rate are shown separately. Ten Hz is a useful observation rate; higher rates can be requested when the link and computer can handle them.

## Command console and safety gates

The console exposes the current protocol command set through library calls: `PING`, `ID`, `GET`, `SETID`, `STREAM 50`, `STREAM 0`, `ACT`, `STOP`, `PARK`, and `CAL all`. The source adapter serializes all calls through one worker thread, as required by the Python client.

- **Default behavior:** the dashboard is safe to inspect; it does not actuate. Read/status/stream commands are available only on a live connection. Demo and replay controls are visibly disabled.
- **ACT/PARK:** disabled unless launched with `--enable-actuation`, `--down-limits MIN MAX`, and `--up-limits MIN MAX` using ranges approved for that assembled robot by the instructor. Sliders only select targets; send occurs only after clicking ACT. ACT is additionally blocked unless the current firmware calibration flag is true. PARK targets 180/180 and is enabled only if both approved ranges include 180.
- **CAL/SETID:** instructor-only and disabled unless `--enable-maintenance` is supplied. Calibration can take minutes and blocks command handling; keep the robot supervised and the physical power switch accessible. SETID changes the calibration key and the AP name after reboot.
- `STOP` freezes the firmware's modeled servo angles; it does **not** cut power. It cannot be serviced while the firmware is blocked in calibration.

Example live motion-enabling invocation (replace all four limits with the instructor's tested range; the placeholders below are not valid shell values):

```text
python tools/robot_visualizer.py --tcp --enable-actuation \
  --down-limits <DOWN_MIN> <DOWN_MAX> --up-limits <UP_MIN> <UP_MAX>
```

A firmware `cal=1` flag is not a complete safety certification and does not separately prove the gyro calibration stage was recently run. Firmware soft limits are broad defaults, not proof of mechanical safety. The health panel is a set of observed checks, **not** a certification that the robot is safe.

## Data meaning and limitations

- `ax/ay/az` are calibrated body acceleration (they include gravity); the `lax`/`flax` groups are gravity-compensated and filtered variants. The exported signals are not uncalibrated ADC/raw IMU values.
- `gx/gy/gz` are already bias-corrected; `fg*` is a filtered diagnostic. `gb*` is calibration bias and `eb*` is the estimator's own integral bias.
- `trust` is a smoothed diagnostic target and is not currently consumed as the estimator's fusion weight.
- Dead-reckoned velocity/position drift and are not localization or ground truth. The current estimator does not fully yaw-align horizontal acceleration; planar mode forces vertical velocity/position to zero. The compass heading is derived from yaw and the board mounting convention, not a true-north reference.
- Reported servo angles are firmware model/profile values, not encoder measurements. An ACT acknowledgement reports an accepted target, not arrival.

## Logging

`--log` writes a firmware-schema CSV containing all streamed telemetry columns, including fields not charted as separate traces. It also writes a timestamped `.events.log` sidecar with command replies, calibration progress, boot diagnostics, and health events. Data under `data/raw/` is ignored by Git by default; review/copy only the files required for a course submission.

For detailed field definitions and limitations, see [`notebooks/01_observe_and_log.ipynb`](../notebooks/01_observe_and_log.ipynb) and the upstream [protocol](https://github.com/VILS-LAB/crawling-bot-v2/blob/dev/docs/PROTOCOL.md) and [telemetry contract](https://github.com/VILS-LAB/crawling-bot-v2/blob/dev/docs/imu/ARCHITECTURE.md#9-telemetry-contract).
