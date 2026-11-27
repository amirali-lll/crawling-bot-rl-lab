# Crawling Bot — Student Learning Lab

A student-first entry point for exploring the university crawling robot and designing an open-ended reinforcement-learning project. The firmware and low-level hardware are maintained separately; this repository focuses on Python, experiments, and student-owned ideas.

## What students need

- Python 3.10 or newer and JupyterLab.
- Access to a robot prepared with the course firmware.
- Connection details from the instructor (USB serial, or TCP when the lab setup provides it).

Students should not need PlatformIO, a firmware toolchain, or to edit embedded code. The current firmware supports serial at 115200 baud and TCP on port 4242. Its default Wi-Fi access point is `ESP32-AP-<id>` at `192.168.4.1`; use the lab-provided network credentials and endpoint. For hardware and protocol details, see the [firmware project documentation](https://github.com/VILS-LAB/crawling-bot-v2/tree/dev/docs), especially [project roles](https://github.com/VILS-LAB/crawling-bot-v2/blob/dev/docs/PROJECT.md), [protocol](https://github.com/VILS-LAB/crawling-bot-v2/blob/dev/docs/PROTOCOL.md), and [calibration](https://github.com/VILS-LAB/crawling-bot-v2/blob/dev/docs/CALIBRATION.md).

## Start here

After this repository is published, clone it, create a Python environment, install the requirements, then launch JupyterLab from the repository root:

```bash
# Replace <course-repository-url> with the URL supplied by your instructor.
git clone <course-repository-url>
cd crawling-bot-rl-labs
python -m venv .venv
# Linux/macOS:
source .venv/bin/activate
# Windows PowerShell: .venv\\Scripts\\Activate.ps1
python -m pip install -r requirements.txt
jupyter lab
```

Open the two introductory notebooks in order:

1. [`00_first_contact.ipynb`](notebooks/00_first_contact.ipynb) — connect from Python, check communication, and inspect a read-only snapshot.
2. [`01_observe_and_log.ipynb`](notebooks/01_observe_and_log.ipynb) — inspect the complete streamed telemetry record and save a sample.

## Complete reference visualizer

The dashboard uses the `crawlingbot` client for live serial/TCP reads and typed telemetry frames. It has six time-series panels, dead-reckoned path and heading instruments, a boot/telemetry checklist, a live signal summary, field inspection, CSV logging, and a command console.

```bash
python tools/robot_visualizer.py --demo   # try the complete dashboard without hardware
python tools/robot_visualizer.py --tcp    # use the lab's TCP endpoint
python tools/robot_visualizer.py --serial auto
python tools/robot_visualizer.py --list-ports
```

The visualizer requests the stream at 10 Hz by default. It displays all 50 fields available in the current stream schema (`i` toggles the field readout) and logs the wide telemetry CSV plus a command/diagnostic event sidecar with `--log`. Basic read/status commands work on a live robot. **ACT/PARK are disabled unless `--enable-actuation` and instructor-approved down/up limits are supplied; CAL/SETID require `--enable-maintenance`.** Slider movement alone never sends an action. See [`tools/README.md`](tools/README.md) for commands, rates, safety gates, and data caveats.

## Student project

This first version focuses on learning the robot interface and understanding its data. It does not include the RL project-design notebook yet. Later project work can leave the task, state representation, actions, reward/objective, learning method, and evaluation to students to investigate and justify rather than presenting a pre-made solution.

The reference client is [`crawlingbot`](https://pypi.org/project/crawlingbot/). TCP support uses Python's standard library; the `serial` extra installs `pyserial` for USB serial connections.

## Safety

Use the robot only in a clear, supervised area and follow the lab instructor's rules. A robot reporting `calibrated=False` must not be moved: the current firmware does not enforce calibration as an actuator interlock. Ask staff to prepare it. Do not assume the firmware's broad default servo limits are mechanically safe for every assembly. Keep the legs supported and pinch points clear for initial approved motion tests. `STOP` freezes the firmware's modeled leg position; it does not cut power, so keep the physical switch accessible. Bound every run and never leave it unattended.

Telemetry contains sensor estimates and firmware-maintained values. In particular, reported leg angles are not encoder feedback, and IMU dead-reckoning velocity/position drift; do not treat them as ground truth without validation.

## Repository status

This local repository is initialized on `main` and has no remote configured yet. Once the course repository is hosted, replace `<course-repository-url>` above with its clone URL.
