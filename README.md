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

Open the notebooks in order:

1. [`00_first_contact.ipynb`](notebooks/00_first_contact.ipynb) — connect from Python, check communication, and inspect a read-only snapshot.
2. [`01_observe_and_log.ipynb`](notebooks/01_observe_and_log.ipynb) — collect and save a short read-only telemetry sample.
3. [`02_open_project.ipynb`](notebooks/02_open_project.ipynb) — design an original learning project.

## Live visualizer

The read-only dashboard uses the same `crawlingbot` client as the notebooks:

```bash
python tools/robot_visualizer.py --demo   # try the UI without hardware
python tools/robot_visualizer.py --tcp    # use the lab's TCP endpoint
python tools/robot_visualizer.py --serial auto
```

It plots attitude, linear acceleration, and gyro data and shows the latest values. It requests telemetry only; it has no motor controls. See [`tools/README.md`](tools/README.md) for keyboard shortcuts and options.

## Student project

Students choose and justify their own task, state representation, actions, reward/objective, learning method, and evaluation. The notebooks provide an interface reference and research questions, not a prescribed RL solution. Keep experiment logs and explain design decisions, limitations, and unsuccessful trials.

The reference client is [`crawlingbot`](https://pypi.org/project/crawlingbot/). TCP support uses Python's standard library; the `serial` extra installs `pyserial` for USB serial connections.

## Safety

Use the robot only in a clear, supervised area and follow the lab instructor's rules. A robot reporting `calibrated=False` must not be moved: the current firmware does not enforce calibration as an actuator interlock. Ask staff to prepare it. Do not assume the firmware's broad default servo limits are mechanically safe for every assembly. Keep the legs supported and pinch points clear for initial approved motion tests. `STOP` freezes the firmware's modeled leg position; it does not cut power, so keep the physical switch accessible. Bound every run and never leave it unattended.

Telemetry contains sensor estimates and firmware-maintained values. In particular, reported leg angles are not encoder feedback, and IMU dead-reckoning velocity/position drift; do not treat them as ground truth without validation.

## Repository status

This local repository is initialized on `main` and has no remote configured yet. Once the course repository is hosted, replace `<course-repository-url>` above with its clone URL.
