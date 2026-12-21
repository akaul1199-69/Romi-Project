# Romi-Project

This is the firmware for my **Pololu Romi** robot. It drives a full printed course with no cable: a lane change, the parking garage, a cup push, a loop, a gap, a slalom, and a reverse finish. It is my term project for ME 4305 Mechatronics II at Cal Poly SLO (Fall 2026). I worked alone, so the team is just me, Anisha Kaul.

> **Portfolio (ME 4305 project page):** <https://akaul1199-69.github.io/Romi-Project/>
> The portfolio explains my design, shows the diagrams and videos, and links back to this repository.

**Result:** all three recorded trials finished CP#0 to CP#8 in 2:17, with the cup in the target and no slalom balls knocked off. The official run was one of the three.

## Checkpoint

| | |
|---|---|
| Checkpoint name | `final_working_set_dec17`, the files that ran the demonstration (Dec 18, 2026) |
| Entry point | `firmware/main.py` (copy it to the board as `main.py`) |
| Mission code | `firmware/mission5.py` (printed banner: "mission5 version 24") |
| Base speed / battery | `BASE = 3.0` rad/s, `V_SUPPLY = 9.7` V (6 AA cells, fresh) |

## Repository layout

| Folder or file | What is in it |
|---|---|
| `README.md` | This file. |
| `firmware/` | The Python code that runs on the Romi board (see the file map below). |
| `docs/` | The portfolio website (GitHub Pages publishes this folder). `index.md` is the page, `_config.yml` sets its theme and title. |
| `docs/figures/` | The diagrams shown on the website (PNG images). The file name says the type: `task_diagram`, `fsm_...` (finite state machine), `control_block_diagram`, `course_steps_flowchart`. |
| `docs/figures/diagram_sources/` | The text files (Graphviz `.dot`) the diagrams are drawn from, so they can be redrawn. |

## File map (`firmware/`)

| File | Role |
|---|---|
| `main.py` | Wire-free start. Loads the saved calibrations, waits for the blue button, builds the tasks, runs the scheduler. |
| `mission5.py` | `TaskLine`: the 27-row `STEPS` table, step state machine, line following, dead-reckoned distance, lane change, turns. |
| `taskmotor.py` | `TaskMotor`: one per wheel. Reads the encoder and runs the PI speed loop. |
| `ClosedLoop.py` | PI controller with anti-windup, and `volts_to_duty`. |
| `motor_AK.py` | Motor driver (PWM, direction, sleep pin). |
| `encoder.py` | Quadrature encoder on a hardware timer (position, velocity). |
| `linesensor.py` | Pololu QTR-HD-13A driver (13 channels, calibration, centroid). |
| `line_calibration.py` | Saves and loads `line_calibration.json`. |
| `bno055.py` | BNO055 IMU driver (yaw rate, heading, calibration profile). |
| `imu_calibration.py`, `imu_startup.py` | Save, load and check the IMU calibration (`imu_calibration.json`). |
| `taskshare.py` | `Share` and `Queue` for passing data between tasks. |
| `main_proj.py` | Tethered tool used **only to calibrate**: asks for a segment, calibrates the line sensor and IMU and saves the two `.json` files. |
| `profiler.py` | Per-task timing wrapper used by `main_proj.py`. |

Supplied by the course firmware, not copied here: `cotask` (cooperative scheduler), `pyb`, `machine`, `micropython`.

## Setup and run

**Hardware:** Pololu Romi chassis, STM32 Nucleo-L476RG, Pololu QTR-HD-13A line array, BNO055 IMU, two bump switches, 6 AA cells.

1. Copy the files in `firmware/` to the top level of the board's `PYBFLASH` drive (so `main.py` sits next to `mission5.py`). Use the USB port that shows the `PYBFLASH` drive, not the ST-LINK port. Eject the drive, then power-cycle.
2. Put the **two calibration files** (`line_calibration.json`, `imu_calibration.json`) on the board. `line_calibration.json` is included in `firmware/`. `imu_calibration.json` is not (see Calibration below), so you need to generate it once. **Without both files, Romi will not start.**
3. Measure the battery pack voltage and set `V_SUPPLY` in `main.py` to match.

**Start a run (what I did on demo day):**
1. Place Romi on CP#0, still, hands clear.
2. Turn on the main power switch (the program starts by itself). Wait about **10 seconds** (calibration load, IMU boot, a 1 s delay before the button is accepted).
3. Press the **blue USER button**. Romi waits 1.5 s (`START_DELAY_MS`), then runs the whole course and stops at the end.
4. To run again: press the black RESET button, put Romi back on CP#0, wait about 10 seconds, press blue. Turn off with the main switch.

## Pins and wiring

| Item | Pins |
|---|---|
| Left motor | PWM B10 (Timer 2 ch3), DIR C9, nSLP C8 |
| Right motor | PWM B3 (Timer 2 ch2), DIR C6, nSLP B9 |
| Left encoder | Timer 3 on B4, B5 |
| Right encoder | Timer 4 on B6, B7 |
| Line sensor (channels 1 to 13) | A0, A1, A4, B0, C1, C0, C2, C3, A6, A7, C5, C4, A5, with ADC sampling on Timer 7 at 5 kHz |
| IMU (software I2C) | SCL B13, SDA B14, reset C10 |
| Bump switches | left C7, right B1 (pull-up, 0 = pressed) |
| Blue button | C13 (0 = pressed) |

## Calibration and settings

- **`line_calibration.json`** (included in `firmware/`): the black and white raw ADC averages for all 13 channels from my Lab 0x06 calibration. I used this same file for the whole project, including the demonstration. It belongs to this robot and this track lighting, so regenerate it on another robot or in different lighting. Format: `{"channels": [...], "black": [13], "white": [13]}`.
- **`imu_calibration.json`** (**not included**): I did not keep a copy, and I returned the Romi chassis to the course after the demonstration, so I could not copy it off the board. It is a 22-byte BNO055 profile saved in `IMUPLUS` mode with the mounting "flat, z up, x forward". It is rejected if the mode or mounting does not match. Anyone reusing this code needs to generate their own with `main_proj.py` (see below).
- **To regenerate both:** connect over USB, run `main_proj.py` (`exec(open('main_proj.py').read())`), and answer **n** at both "Use it?" prompts. Calibrate the line sensor on the real track in the real lighting. `main_proj.py` also imports `taskuser.py` and `line_startup.py`, which are course/lab files that are not part of the wire-free run.
- **Settings in `main.py`:** `BASE = 3.0` rad/s, `LINE_KP = 0.05`, `INNER_KP = 0.5`, `INNER_KI = 2.0`, `V_SUPPLY = 9.7` V, `START_DELAY_MS = 1500`.
- **Slalom settings in `mission5.py`:** the slalom step uses its own base speed and line gain, `SLALOM_BASE = 2.0` rad/s and `SLALOM_KP = 0.08`, instead of the values in `main.py`.
- **Track distances in `mission5.py`** (mm, tuned on this track at `BASE = 3.0`, and at `SLALOM_BASE = 2.0` for the slalom): for example `PUSH_MM = 388`, `SLALOM_MM = 1800`, `REV_WEST_MM = 370`, `REV_NORTH_MM = 290`. **Changing the base speed changes where every step after the first one starts, so the distances would need retuning.**

## Interfaces: units and signs

- Wheel speeds and setpoints are in **rad/s**, positive = forward. The right encoder is mounted mirrored, so `ENC_SIGN_R = -1`.
- Line centroid `c` is in **mm**, positive = line to Romi's **left**.
- IMU yaw rate and heading are positive-left, but in `mission5.py` a `TURN`/`TURNG` argument of **+degrees turns Romi to the right** (and negative to the left). Check this before reusing the turn steps.
- Distances in `STEPS` are in mm, and a negative `DRIVE` distance means reverse.
- Task wiring: the motor tasks read setpoints (`left_sp`, `right_sp`) and write measured speeds (`omega_L`, `omega_R`) as `Share`s. Only `TaskLine` writes the setpoints.

## What was tested

- **Tested:** the whole course from CP#0 to CP#8, three recorded trials, all finished in 2:17, cup in target, 0 balls off (see the portfolio for the table and videos). Wire-free start, including a full power-off and power-on.
- **Not tested:** other base speeds, other battery voltages, other lighting, other robots, and starting part-way through the course (`START_STEP != 0` skips the garage alignment).
- **Known limitations:** `CARRY_ON = True` means a step that fails prints a warning and the run continues instead of stopping. The distances rely on wheel encoders, so wheel slip shifts where a step ends.

## Reproduce the check

Copy `firmware/` and the two calibration files to the board, set `V_SUPPLY` to the measured pack voltage, put Romi on CP#0, power on, wait 10 s, and press blue. Then compare your checkpoint times with the table on the portfolio page.
