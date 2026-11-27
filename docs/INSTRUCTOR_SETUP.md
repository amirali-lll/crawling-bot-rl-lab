# Instructor setup checklist

This learning repository assumes the platform is ready before students begin. The firmware source remains in the separate [crawling-bot-v2 repository](https://github.com/VILS-LAB/crawling-bot-v2/tree/dev); students use this repository's Python client and notebooks only.

## Prepare each robot

- Flash and smoke-test the course-approved firmware before class. Students should not need PlatformIO or a firmware build environment.
- Run the full guided `CAL` procedure on each new or disturbed robot, following the OLED prompts and the firmware's [calibration guide](https://github.com/VILS-LAB/crawling-bot-v2/blob/dev/docs/CALIBRATION.md). Do not leave students to calibrate without supervision: the procedure takes minutes, requires six orientations and a slow rotation, and blocks command handling while it runs.
- Verify the client reports `calibrated=True`, but remember this status does not separately prove that a gyro stage was performed recently. Run the complete calibration procedure on new robots.
- Verify a robot-specific safe servo range and a known-good test pose on the assembled mechanism. The firmware's broad 0–180 degree defaults are not a guarantee of mechanical safety.
- Identify a physical power switch and keep the robot supported for first motion tests. `STOP` is a software command that freezes the modeled leg position; it is not a power cutoff. The firmware has no servo encoders, so reported leg angles are commanded/profile values rather than independent position measurements.

## Give students connection details

The current firmware exposes the same newline command protocol over:

- **USB serial:** 115200 baud; provide the OS-specific port name. Close other serial monitors while students use the port.
- **TCP:** port 4242. In the default access-point setup, the SSID is `ESP32-AP-<id>` and the robot is reachable at `192.168.4.1`. Give students the actual network credentials and endpoint for the lab; do not assume every setup uses defaults.

The `crawlingbot` package is installed from PyPI by `requirements.txt`; its optional `serial` extra provides USB serial support. Students only edit connection settings in notebook cells.

## Before any student movement

- Require the student to read `calibrated=True` and the lab-approved target range before issuing any action. The present firmware accepts `ACT` even if calibration is incomplete, so the client-side check is deliberate.
- Have students support the robot, clear pinch points, use short bounded trials, and keep an operator at the physical power switch.
- Review their stop/recovery behavior and confirm no training loop can run without a time/episode limit.
- Use an isolated lab network if using TCP; the robot's access-point command service is not authenticated per command.

## Notebook expectations

The notebooks are intentionally not an answer key: students choose the task, observations, action representation, reward/objective, algorithm, and evaluation. The first two notebooks are read-only; the actuator template in the open-project notebook is fully commented out and contains no suggested targets.
