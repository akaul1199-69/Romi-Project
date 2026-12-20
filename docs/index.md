---
layout: default
title: "ME 4305 Term Project: Romi Line-Following Robot"
---

# ME 4305 Term Project: Romi Line-Following Robot

**Anisha Kaul** · ME 4305 Mechatronics II · Cal Poly San Luis Obispo · Fall 2026 (solo team)

**Project repository (code and setup instructions):** [github.com/akaul1199-69/Romi-Project](https://github.com/akaul1199-69/Romi-Project)

**Result in one line:** Romi finished the whole course, CP#0 to CP#8, in **all three recorded trials, each in 2:17**, with the cup pushed into the target circle and no slalom balls knocked off. The official demonstration run was one of those three.

Sections: [1. Project and strategy](#1-project-and-strategy) · [2. Theory and implementation](#2-theory-and-implementation) · [3. Diagrams and evidence](#3-diagrams-and-evidence) · [4. Demonstration videos](#4-demonstration-videos)

---

## 1. Project and strategy

**The objective.** Romi is a small differential-drive robot (two driven wheels, one motor each) built on a Pololu Romi chassis with an STM32 Nucleo-L476RG board running MicroPython. It has to drive a printed track without a cable, starting from a blue-button press at checkpoint CP#0. The course, in order:

1. follow the line and **change lanes** to a neighboring line,
2. drive into the **parking garage** and touch the wall with the bump switches,
3. **push a cup** into a dotted circle,
4. follow the line around a **loop** for one lap (CP#4A to CP#4D),
5. cross a **gap** with no line, then weave through the **slalom** without knocking off ping-pong balls,
6. **reverse** from CP#7 to finish on CP#8.

**How the maneuvers are sequenced.** The whole course is one table of 27 steps (`STEPS` in `firmware/mission5.py`). Each step says what Romi does (follow the line, drive straight, turn, ...) and what **event ends the step**. When the event fires, the program moves to the next row. 

See the course-steps flow chart in section 3 for all 27 steps, colored by the event that ends each step.

**Which sensor decides what.** Each sensor has one job:

| Sensor | Used for |
|---|---|
| 13-channel line sensor | **Steering** while on a line. It also ends a few steps: finding the new line after the lane change, the cross bar, and the line after the gap. |
| Wheel encoders | Wheel speed for the motor controllers, and **distance traveled**, which ends most steps (see below). |
| IMU (BNO055) | Heading and turn rate: holding a straight heading where there is no line, the 90° turns, and the lane change. |
| Bump switches | Ending the drive to the garage wall. |

**The distinctive technique: dead reckoning to move between sections.** Most steps are ended by **distance traveled** (11 of the 24 steps that actually run end by distance alone, and three more use distance in part: the lane change, the cross-bar roll-through, and the gap), computed from the wheel encoders. In the course's terms this is *dead reckoning* (Lab 0x07): adding up small estimated movements, here wheel speed times time, from the start of each step. The line sensor steers; the distance decides when a section is over. The distance count restarts at the start of every step, so an error in one section does not carry into the next. The IMU then takes over for the turn or alignment at the end of the section.

*Why this choice.* Much of the track has no line to find (the garage, the cup push, the loop exit, the reverse finish), and a distance trigger works there. The lane-change estimate from Lab 0x07 already used the same idea for sideways distance, so I extended it to forward distance for the whole course.

*Trade-off.* Distance is an estimate. The encoder counts wheel rotation, so wheel slip, or a slightly wrong wheel radius, counts distance Romi did not travel. The distances were also tuned at one base speed (3.0 rad/s), and the first step is timed (2 s), so a different speed moves where every later step starts. Changing the speed means retuning the distances.

---

## 2. Theory and implementation

**Task structure.** The firmware is a cooperative scheduler (`cotask`) with four tasks, shown in the task diagram in section 3:

- two **motor tasks** (priority 2, every 10 ms): one per wheel. Each reads its encoder, runs a PI speed controller, and drives the motor.
- one **line/mission task** (priority 1, every 20 ms): `TaskLine` in `mission5.py`. It reads the line sensor and IMU, runs the step table, and is the **only** task that writes wheel setpoints, so two behaviors can never send conflicting commands.
- one **start task** (priority 0): waits for the blue button, waits 1.5 s so hands are clear, then starts the run.

Tasks pass data through `Share` objects (one value) and `Queue` objects (taskshare.py), so no task calls another directly.

**From a steering decision to a wheel command** (the control block diagram in section 3 shows this):

1. The line sensor gives a centroid `c` in mm (positive = line to the left). The line follower computes a correction `corr = Kp·c + Kd·dc/dt`, limited to ±3 rad/s, and slows the base speed by up to 35 % when `|c|` is large.
2. The mixer turns that into wheel-speed requests: `left = base − corr`, `right = base + corr` (in rad/s).
3. Each motor task compares its request with the measured wheel speed from its encoder. A **PI controller** (`ClosedLoop`) turns the error into a voltage, limited to ±`V_SUPPLY` (9.7 V), and the voltage becomes a PWM duty cycle: `duty = 100·V / V_SUPPLY`.

Away from lines, the IMU does the steering: `d = KP_W·(w* − yaw_rate)`, with the requested yaw rate set from the heading error, so Romi holds a heading across the garage, the cup push and the reverse moves.

**Dead-reckoned distance.** `TaskLine._odo()` runs every pass:

```python
self.dist += WHEEL_R / 2 * (omega_L + omega_R) * dt    # WHEEL_R = 0.035 m
```

Each wheel speed comes from its encoder: counts changed since the last update, divided by the time, converted with 1440 counts per revolution. A step compares `(dist − dist0)` with its target distance and finishes when it gets there.

**The step state machine.** `TaskLine` runs five states (state diagram in section 3). In S3 RUN each pass runs one tick of the current step. When the step ends, Romi stops its wheels for 250 ms (S4 PAUSE) and the next step begins. The lane-change steps are the exception: they run as one continuous motion with no pause. If a step cannot finish (for example, a turn times out), `CARRY_ON = True` makes the program print a warning and go to the next step instead of stopping, so one miss does not end the run.

**The lane change** (from Lab 0x07) estimates sideways displacement `d̂` by adding `v̂ · ψ · dt` (speed times heading error times time) until it reaches half the 200 mm lane spacing, then turns back until the line sensor sees the new line.

**Design decisions that came from testing:**

- *The gap step ignores the line sensor for its first 110 mm.* Without that, it stopped on the loop line it had just left. Romi first spins to straight (aiming 2° past, then holding that heading), drives 110 mm blind, then stops when the line sensor sees the CP#5 line.
- *The slalom ends by distance (1800 mm), not by "line lost".* The line-lost check never fired near CP#7. The slalom also uses its own slower base speed (2.0 rad/s) and a higher line gain (0.08), which worked in testing.
- *`mission5` is imported first in `main.py`.* Importing it later gave a `MemoryError` on the board.
- *`V_SUPPLY` must match the battery.* The controllers convert volts to duty with it, and the lane change is sensitive to it. I measured the pack and used 9.7 V.

---

## 3. Diagrams and evidence

These figures were redrawn from the final code, in the course's task-diagram and state-transition-diagram notation. (The TP 0x01 plan had a separate mission-coordinator task and interrupt routines; the final system does not.)

### Task diagram

Boxes are tasks, and each arrow is one shared data item, labeled with its name and type. The two motor tasks are the same code running twice (left and right), so they share one box.

![Task diagram]({{ 'figures/task_diagram.png' | relative_url }})

*Figure 1 - Task diagram: the three tasks and the shared data they exchange.*

**Table 1. Task timing and priority.**

| Task | Period | Priority | Justification |
|---|---|---|---|
| MOTOR L / MOTOR R | 10 ms | 2 | Highest priority. The PI wheel-speed loop and the encoder velocity need a steady sample time, so these tasks must run on schedule. |
| LINE | 20 ms | 1 | The line-sensor period from Lab 0x06. Each pass reads the 13-channel sensor and the IMU and runs one tick of the current step. It runs below the motors so the wheel loops are not delayed. |
| START | 10 ms | 0 | Lowest priority. It mostly waits (for the button, then for the mission to end), so it only uses time the other tasks leave free. |

**Table 2. Shared data.** All are single-value `Share` objects (length 1). The "left/right" items exist once per motor task.

| Shared data | Type | Owner | Purpose |
|---|---|---|---|
| `line_go` | `share<uint8>` | START | 1 tells LINE to start the mission. |
| `line_done` | `share<uint8>` | LINE | 0 while running, 1 when the mission finished, 2 if it stopped on a failure. START waits on it. |
| `line_base` | `share<float>` | START | Base wheel speed for line following [rad/s] (3.0). |
| `line_kp` | `share<float>` | START | Line-following gain [(rad/s)/mm] (0.05). |
| `left_go`, `right_go` | `share<uint8>` | START | 1 enables a motor task. LINE sets them back to 0 when the mission ends. |
| `left_kp`, `right_kp` | `share<float>` | START | Proportional gain of the wheel-speed PI loop. |
| `left_ki`, `right_ki` | `share<float>` | START | Integral gain of the wheel-speed PI loop. |
| `follow_mode` | `share<uint8>` | START | 1 tells the motor tasks they are line following (they run until stopped) instead of a timed step test. |
| `left_sp`, `right_sp` | `share<float>` | LINE | Wheel-speed requests [rad/s]. LINE is the only task that writes them during the run (START sets them to 0 once before the run begins). |
| `omega_L`, `omega_R` | `share<float>` | MOTOR L / R | Measured wheel speeds [rad/s] from the encoders. LINE uses them for the distance estimate. |

### State-transition diagrams

States are ellipses, transitions are labeled `[CONDITION / ACTION]`, and each diagram has a START box. Self-transitions are drawn only where they help.

**LINE task (`TaskLine`).** This is the mission task. In S3 RUN each pass does one tick of the current course step, so a step that takes seconds is many short passes and the task never blocks.

![State diagram of the LINE task]({{ 'figures/fsm_line_task.png' | relative_url }})

*Figure 2 - FSM (state transition diagram) of the LINE task.*

| State | Work done in the state |
|---|---|
| S1 INIT | Clears the go and done shares. |
| S2 IDLE | Waits for `line_go`. |
| S3 RUN | Updates the distance estimate, then runs one tick of step `STEPS[i]` (line following, driving straight, turning, ...). The step's own end trigger decides when it is done. |
| S4 PAUSE | Wheel setpoints at 0 for 250 ms between steps. |
| S5 END | Motors stopped, `line_done` set. Waits for `line_go` to clear. |

In the code, `go==0` (an abort) is checked before everything else, which is why it can leave from S3 and S4. A failed step is treated like a finished one because `CARRY_ON = True`.

**MOTOR L and MOTOR R tasks (`TaskMotor`).** One diagram covers both, since they run the same logic with their own motor, encoder and controller. In the final run only the "following" path is used (S1, S2, S3); S4 belongs to the step-test mode from the earlier labs.

![State diagram of the motor tasks]({{ 'figures/fsm_motor_tasks.png' | relative_url }})

*Figure 3 - FSM (state transition diagram) of the MOTOR L and MOTOR R tasks.*

**START task (`starter()` in `main.py`).** Waits for the blue button, then starts the mission.

![State diagram of the START task]({{ 'figures/fsm_start_task.png' | relative_url }})

*Figure 4 - FSM (state transition diagram) of the START task.*

### Course steps (flow chart)

This is not a state diagram; it is the table that S3 RUN steps through, colored by the event that ends each step (see section 1).

![The 27 course steps]({{ 'figures/course_steps_flowchart.png' | relative_url }})

*Figure 5 - Flow chart of the 27 course steps, colored by what ends each step.*

### Control block diagram

How the sensors feed the loops that command the motors. The blue box is the dead-reckoning distance that ends steps.

![Control block diagram]({{ 'figures/control_block_diagram.png' | relative_url }})

*Figure 6 - Control block diagram: how requests and measurements become motor commands.*

**Evidence: three full-course trials.** Times are from the class spreadsheet (m:ss, first noticeable motion = 0:00). I read the 12 time columns as CP#0, 1, 2, 3, 4A, 4B, 4C, 4D, 5, 6, 7, 8.

| Trial | CP#0 | CP#1 | CP#2 | CP#3 | 4A | 4B | 4C | 4D | CP#5 | CP#6 | CP#7 | CP#8 | Cup | Balls off | Final |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 (official) | 0:00 | 0:12 | 0:21 | 1:05 | 1:13 | 1:17 | 1:21 | 1:26 | 1:35 | 1:52 | 2:04 | 2:17 | In target | 0 | **2:17** |
| 2 (additional) | 0:00 | 0:11 | 0:21 | 1:05 | 1:12 | 1:16 | 1:21 | 1:26 | 1:35 | 1:52 | 2:05 | 2:17 | In target | 0 | **2:17** |
| 3 (additional) | 0:00 | 0:12 | 0:22 | 1:05 | 1:13 | 1:17 | 1:21 | 1:26 | 1:34 | 1:52 | 2:04 | 2:17 | In target | 0 | **2:17** |

**What the table shows.** All three trials reached CP#8, and each finished in 2:17 with no penalties. At every checkpoint the three trials differ by **at most 1 second**, so the course sequence, which is driven mostly by dead-reckoned distances, repeated closely. That supports the claim that distance triggers were reliable at the one speed and battery they were tuned for. It does not show they would hold at another speed, and I did not test that.

I did not record scheduler profiler data for the final runs, so none is shown here.

---

## 4. Demonstration videos

All videos are on Google Drive.

### Official run (trial 1): finished CP#8 in 2:17

<iframe src="https://drive.google.com/file/d/1x5Uqxt1mYWYx0gwmLol0H9p_8cOUTUvJ/preview" width="640" height="360" allow="autoplay" allowfullscreen></iframe>

[Open the official run on Drive](https://drive.google.com/file/d/1x5Uqxt1mYWYx0gwmLol0H9p_8cOUTUvJ/view)

**What to watch for:** the lane change early on; Romi stopping at the garage wall and backing off; the cup pushed into the dotted circle; one lap of the loop; the gap, where Romi spins straight and drives across; the slalom without touching a ball; and the **reverse finish** onto CP#8. When Romi pauses and makes small corrections at a corner, that is the IMU rotating it to the exact heading before the next section.

### Additional trial 2: finished CP#8 in 2:17

<iframe src="https://drive.google.com/file/d/1GxAPiyMMnG42h4fflsYEK-mbg3oL_4Y1/preview" width="640" height="360" allow="autoplay" allowfullscreen></iframe>

[Open trial 2 on Drive](https://drive.google.com/file/d/1GxAPiyMMnG42h4fflsYEK-mbg3oL_4Y1/view)

**What to watch for:** the same sequence as the official run, with every checkpoint within 1 second of it.

### Additional trial 3: finished CP#8 in 2:17

<iframe src="https://drive.google.com/file/d/1Dl8uuAQl0vm4xZrNfzKooMnPiq2N-O6l/preview" width="640" height="360" allow="autoplay" allowfullscreen></iframe>

[Open trial 3 on Drive](https://drive.google.com/file/d/1Dl8uuAQl0vm4xZrNfzKooMnPiq2N-O6l/view)

**What to watch for:** again the same sequence; this is the third full finish, which is what the repeatability scoring asks for.

### What Romi completed, and limitations

Romi completed the full course in all three trials: cup in the target, zero balls off. Limitations that remain:

- The distances are tuned at one base speed (3.0 rad/s) and one battery voltage (9.7 V); other speeds would need retuning.
- Distance is an estimate, so wheel slip can shift where a section ends. The line-based and bump-switch steps re-anchor Romi at several points.
- The calibration files belong to this robot and this lighting; another robot needs its own.
- With `CARRY_ON = True`, a step that fails is skipped instead of stopping the run. This did not happen in the recorded trials, but it means a failure could go unnoticed unless you read the serial output.

---

[Back to the project repository](https://github.com/akaul1199-69/Romi-Project)
