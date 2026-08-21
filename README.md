# Python MTD/RA 2D Challenge

MicroPython software for a **Pololu 3pi+ 2040 Robot** developed for the SUTD Term 1 2D robotics challenge. The project builds on Pololu's MicroPython robot library and combines line following, obstacle detection, lane switching, course-marker detection, display feedback, and sound.

## Demo video

[![Watch the Python MTD/RA 2D Challenge demo](https://img.youtube.com/vi/0oXMEmO5KOc/maxresdefault.jpg)](https://www.youtube.com/watch?v=0oXMEmO5KOc)

[Watch the robot complete the challenge on YouTube](https://www.youtube.com/watch?v=0oXMEmO5KOc).

## Challenge behaviour

The main challenge program is [`2d_challenge.py`](2d_challenge.py). It is designed to:

- calibrate the five reflectance sensors by rotating the robot over the course surface;
- follow a black line using proportional and derivative steering corrections;
- detect a collision with the front bump sensors;
- switch to following the contrasting lane after an obstacle;
- reduce speed while navigating the alternate lane;
- identify the calibrated sensor pattern associated with a red course marker;
- perform a timed turn and return to normal speed after detecting the marker;
- show the current mode and speed on the OLED display; and
- play a melody in the background while the robot is running.

The line-following loop runs on the RP2040's second core with MicroPython's `_thread` module.

## Hardware

- Pololu 3pi+ 2040 Robot
- Five downward-facing line sensors
- Left and right front bump sensors
- Built-in OLED display
- Built-in buzzer
- A compatible USB cable for programming and power
- A course with line, obstacle, and marker features matching the calibrated thresholds

## Repository layout

| Path | Purpose |
| --- | --- |
| `2d_challenge.py` | Integrated 2D challenge solution |
| `1d_challenge.py` | Earlier line-following and marker-detection challenge code |
| `line_follower.py` | PID-style line-following example |
| `wall_bumper.py` | Bumper-based collision and turning example |
| `gyro_turn.py`, `face_uphill.py` | IMU-based motion examples |
| `*_test.py`, `*_demo.py` | Hardware tests and subsystem demonstrations |
| `pololu_3pi_2040_robot/` | Pololu MicroPython hardware library bundled with the project |
| `main.py`, `menu.py`, `run_file.py` | On-robot startup menu and program launcher |
| `licenses/` | Third-party license notices |

## Getting started

1. Install the MicroPython firmware for the Pololu 3pi+ 2040 by following the [Pololu getting-started guide](https://www.pololu.com/3pi/start).
2. Connect the robot to a computer by USB and open its MicroPython filesystem with an editor such as Thonny.
3. Copy the repository files and the `pololu_3pi_2040_robot` directory to the robot.
4. Reset the robot. The bundled `main.py` displays a startup menu for six seconds.
5. Press **C** during startup, select `2d_challenge.py`, and launch it.
6. Place the robot on the course. Press and release a front bumper when prompted by the display; the robot will then rotate to calibrate its line sensors before starting.

Keep the robot raised off the ground during initial tests so that unexpected motor movement cannot make it drive away.

## Tuning

Course lighting, surface materials, battery voltage, and robot edition can affect sensor readings and motion. The main values to tune in `2d_challenge.py` are:

- `calibration_speed` and `calibration_count` for sensor calibration;
- `max_speed_2d_challenge` and `slow_speed` for driving speed;
- the `p * 90 + d * 2000` steering expression for line-following response;
- the five red-marker sensor ranges (`L2_cond` through `R2_cond`); and
- `turn_speed` and `turn_time_ms` for the timed turn.

Tune at low speed first and change one parameter at a time. The marker thresholds in the repository are course-specific and should be recalibrated if the surface or lighting changes.

## Credits and licensing

The hardware support package and several examples are derived from Pololu's MicroPython software for the 3pi+ 2040 Robot. See the license files in the repository and the [`licenses`](licenses) directory for the applicable terms and third-party notices.
