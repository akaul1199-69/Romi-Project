---
layout: default
title: "ME 4305 Term Project: Romi Robot"
---

# ME 4305 Term Project: Romi Robot

**Anisha Kaul** · ME 4305 Mechatronics II · Cal Poly San Luis Obispo · Fall 2026 (solo team)

**Project repository (code and setup instructions):** [github.com/akaul1199-69/Romi-Project](https://github.com/akaul1199-69/Romi-Project)

**Result:** Romi finished the whole course (CP#0 to CP#8) in all three recorded trials, each in 2:17. In every trial the cup ended up in the target circle and no slalom balls fell off. The official run was one of the three.

**Sections:**

- [1. Project and Strategy](#1-project-and-strategy)
- [2. Theory and Implementation](#2-theory-and-implementation)
- [3. Diagrams and Evidence](#3-diagrams-and-evidence)
- [4. Demonstration Videos](#4-demonstration-videos)

---

## 1. Project and Strategy

### The Objective

Romi is a small robot with two driven wheels (one motor on each), built on a Pololu Romi chassis with an STM32 Nucleo-L476RG board running MicroPython. The goal is to drive a printed track with no cable, starting when I press the blue button at checkpoint CP#0. In order, the course is:

1. follow the line and **change lanes** to a neighboring line,
2. drive into the **parking garage** and touch the wall with the bump switches,
3. **push a cup** into a dotted circle,
4. follow the line around a **loop** for one lap (CP#4A to CP#4D),
5. cross a **gap** with no line, then weave through the **slalom** without knocking off ping-pong balls,
6. **reverse** from CP#7 to finish on CP#8.

[![The game track with checkpoints CP#0 to CP#8]({{ 'figures/game_track.png' | relative_url }})]({{ 'figures/game_track.png' | relative_url }})

*Figure 1. The game track, with the checkpoints (CP#) labeled. This drawing was provided with the course. Click any figure on this page to open it full size.*

**How to read the track:** Romi starts on CP#0 at the top left and follows the top line, then changes lanes to the line below it. That line runs through CP#1 and CP#2 and curves down into the garage on the right. In the garage Romi drives into the wall, backs off, and then pushes the cup from the dashed circle into the dotted circle (the arrow). After that it follows the line down to CP#3, around the loop (CP#4A to CP#4D), and across the gap to CP#5. Then it weaves through the slalom past the three ping-pong balls (the small dotted circles), goes around to CP#6, and ends the line at CP#7. From there Romi reverses to finish on CP#8, which is the same spot as CP#0.

### How the Course Is Sequenced

I wrote the whole course as one table of 27 steps (`STEPS` in `firmware/mission5.py`). Each row says what Romi should do (follow the line, drive straight, turn, and so on) and which event ends that step. When the event happens, the program moves on to the next row. The flow chart in section 3 shows all 27 steps, colored by what ends each one.



**Which sensor does what:** Each sensor has its own job:

| Sensor | Used for |
|---|---|
| 13-channel line sensor | **Steering** while on a line. It also ends a few steps: finding the new line after the lane change, the cross bar, and the line after the gap. |
| Wheel encoders | Wheel speed for the motor controllers, and **distance traveled**, which ends most steps (see below). |
| IMU (BNO055) | Heading and turn rate: holding a straight heading where there is no line, the 90° turns, and the lane change. |
| Bump switches | Ending the drive to the garage wall. |

### The Technique: Dead Reckoning Between Sections

The technique I want to highlight is dead reckoning. Most steps end when Romi has driven a set distance, and that distance is computed from the wheel encoders (11 of the 24 steps that actually run end this way, and three more partly use distance: the lane change, the roll-through after the cross bar, and the gap). In this course that idea is called dead reckoning (Lab 0x07): adding up small estimated movements, here wheel speed times time, starting from the beginning of each step. The line sensor does the steering, and the distance decides when a section is over. The count restarts at every step, so an error in one section does not follow Romi into the next. When a section ends, the IMU takes over for the turn or alignment.

**Why I chose this:** A lot of the track has no line to find (the garage, the cup push, the loop exit, and the reverse finish), and a distance trigger still works there. Lab 0x07 already used the same idea for the sideways distance in the lane change, so I extended it to forward distance for the whole course.

**Trade-off:** The downside is that distance is only an estimate. The encoders count wheel rotation, so if a wheel slips, or the wheel radius I used is a little off, the program counts distance that Romi did not actually travel. I also tuned the distances at a base speed of 3.0 rad/s for most of the course, with the slalom running at its own slower speed (2.0 rad/s). The first step is timed (2 s), and the lane change after it covers more track at a higher speed, so a different base speed would change where the later steps start. A faster Romi would also slip more, so I would expect to retune the distances.

---

## 2. Theory and Implementation

### Task Structure

The firmware runs on a cooperative scheduler (`cotask`) with four tasks, shown in the task diagram in section 3:

- Two **motor tasks** (priority 2, every 10 ms), one for each wheel. Each one reads its encoder, runs a PI speed controller, and drives its motor.
- One **line/mission task** (priority 1, every 20 ms), which is `TaskLine` in `mission5.py`. It reads the line sensor and the IMU, runs the step table, and is the **only** task that writes wheel setpoints, so two behaviors can never send the motors conflicting commands.
- One **start task** (priority 0), which waits for the blue button, waits 1.5 s so my hands are clear, and then starts the run.

Tasks share data through `Share` objects (one value each) and `Queue` objects (`taskshare.py`), so no task has to call another one directly.

### From Steering Decision to Wheel Command

The control block diagram in section 3 shows this path.

1. The line sensor gives a centroid `c` in mm (positive means the line is to the left). The line follower computes a correction `corr = Kp·c + Kd·dc/dt`, limited to ±3 rad/s, and slows the base speed by up to 35 % when `|c|` is large.
2. The mixer converts this into wheel-speed requests: `left = base − corr` and `right = base + corr`, in rad/s.
3. Each motor task compares its request to the wheel speed measured by its encoder. The PI controller (`ClosedLoop`) turns the error into a voltage, limited to ±`V_SUPPLY` (9.7 V), and that voltage becomes a PWM duty cycle: `duty = 100·V / V_SUPPLY`.

Where there is no line, the IMU does the steering instead: `d = KP_W·(w* − yaw_rate)`, where the requested yaw rate comes from the heading error. This keeps Romi on a fixed heading through the garage, the cup push, and the reverse moves.

### Dead-Reckoned Distance

`TaskLine._odo()` runs on every pass:

```python
self.dist += WHEEL_R / 2 * (omega_L + omega_R) * dt    # WHEEL_R = 0.035 m
```

Each wheel speed comes from its encoder: the change in counts since the last update, divided by the elapsed time and converted using 1440 counts per revolution. A step compares `(dist − dist0)` to its target distance and finishes when it gets there.

### The Step State Machine

`TaskLine` has five states (see the state diagram in section 3). In S3 RUN, each pass runs one tick of the current step. When a step ends, Romi stops its wheels for 250 ms (S4 PAUSE) and then the next step begins. The lane-change steps are the exception because they run as one continuous motion with no pause. If a step cannot finish (for example, a turn times out), `CARRY_ON = True` makes the program print a warning and move on to the next step instead of stopping, so one miss does not end the whole run.

### The Lane Change

This maneuver (from Lab 0x07) estimates the sideways displacement `d̂` by adding up `v̂ · ψ · dt` (speed times heading error times time) until it reaches half of the 200 mm lane spacing. Then Romi turns back until the line sensor sees the new line.

### Design Decisions from Testing

These choices came out of testing on the track:

- *The gap step ignores the line sensor for its first 110 mm.* Without this, Romi stopped on the loop line it had just left. Now Romi first spins until it is straight (aiming 2° past straight and then holding that heading), drives 110 mm without looking at the sensor, and then stops when the sensor sees the CP#5 line.
- *The slalom ends by distance (1800 mm) instead of "line lost".* The line-lost check never triggered near CP#7. The slalom also uses its own slower base speed (2.0 rad/s) and a higher line gain (0.08), which worked in testing.
- *`mission5` is imported first in `main.py`.* When I imported it later, the board ran out of memory (`MemoryError`).
- *My lane change turned out to be sensitive to the battery voltage.* The controllers use `V_SUPPLY` to convert volts to duty cycle, so it has to match the real pack. I measured my battery pack and set it to 9.7 V.

---

## 3. Diagrams and Evidence

These figures were redrawn from the final code, using the course's task diagram and state-transition diagram notation. (My TP 0x01 plan had a separate mission-coordinator task and interrupt routines, but the final system does not use them.)

### Task Diagram

Each box is a task, and each arrow is one shared data item labeled with its name and type. The two motor tasks run the same code (one for each wheel), so they share one box.

[![Task diagram]({{ 'figures/task_diagram.png' | relative_url }})]({{ 'figures/task_diagram.png' | relative_url }})

*Figure 2. Task diagram: the tasks and the shared data they exchange.*

*Table 1. Task timing and priority.*

| Task | Period | Priority | Justification |
|---|---|---|---|
| MOTOR L / MOTOR R | 10 ms | 2 | Highest priority. The wheel-speed PI loop and the encoder velocity need a steady sample time, so these tasks have to run on schedule. |
| LINE | 20 ms | 1 | This is the line-sensor period from Lab 0x06. Each pass reads the 13-channel sensor and the IMU and runs one tick of the current step. It runs below the motors so the wheel loops do not get delayed. |
| START | 10 ms | 0 | Lowest priority. It mostly waits (first for the button, then for the mission to end), so it only uses time the other tasks leave free. |

All of the shared data items are single-value `Share` objects (length 1). Items marked left/right exist once for each motor task.

*Table 2. Shared data.*

| Shared data | Type | Owner | Purpose |
|---|---|---|---|
| `line_go` | `share<uint8>` | START | 1 tells LINE to start the mission. |
| `line_done` | `share<uint8>` | LINE | 0 while running, 1 when the mission finished, 2 if it stopped on a failure. START waits on it. |
| `line_base` | `share<float>` | START | Base wheel speed for line following [rad/s] (3.0). |
| `line_kp` | `share<float>` | START | Line-following gain [(rad/s)/mm] (0.05). |
| `left_go`, `right_go` | `share<uint8>` | START | 1 enables a motor task. LINE sets them back to 0 when the mission ends. |
| `left_kp`, `right_kp` | `share<float>` | START | Proportional gain of the wheel-speed PI loop. |
| `left_ki`, `right_ki` | `share<float>` | START | Integral gain of the wheel-speed PI loop. |
| `follow_mode` | `share<uint8>` | START | 1 tells the motor tasks that they are line following (they keep running until stopped) instead of doing a timed step test. |
| `left_sp`, `right_sp` | `share<float>` | LINE | Wheel-speed requests [rad/s]. LINE is the only task that writes them during the run (START sets them to 0 once before the run begins). |
| `omega_L`, `omega_R` | `share<float>` | MOTOR L / R | Measured wheel speeds [rad/s] from the encoders. LINE uses them for the distance estimate. |

### State-Transition Diagrams

States are ellipses and transitions are labeled `[CONDITION / ACTION]`. Each diagram has a START box, and I only drew self-transitions where they help.

**LINE task (`TaskLine`):** This is the mission task. In S3 RUN each pass does one tick of the current course step, so a step that lasts several seconds is many short passes and the task never blocks.

[![State diagram of the LINE task]({{ 'figures/fsm_line_task.png' | relative_url }})]({{ 'figures/fsm_line_task.png' | relative_url }})

*Figure 3. FSM (state transition diagram) of the LINE task.*

| State | Work done in the state |
|---|---|
| S1 INIT | Clears the go and done shares. |
| S2 IDLE | Waits for `line_go`. |
| S3 RUN | Updates the distance estimate, then runs one tick of step `STEPS[i]` (line following, driving straight, turning, ...). The step's own end trigger decides when it is done. |
| S4 PAUSE | Wheel setpoints at 0 for 250 ms between steps. |
| S5 END | Motors stopped, `line_done` set. Waits for `line_go` to clear. |

In the code, an abort (`go==0`) is checked before anything else, which is why it can leave from S3 and S4. A failed step is treated like a finished one because `CARRY_ON = True`.

**MOTOR L and MOTOR R tasks (`TaskMotor`):** One diagram covers both since they run the same logic, each with its own motor, encoder and controller. In the final run only the line-following path is used (S1, S2, S3). S4 is for the step-test mode from the earlier labs.

[![State diagram of the motor tasks]({{ 'figures/fsm_motor_tasks.png' | relative_url }})]({{ 'figures/fsm_motor_tasks.png' | relative_url }})

*Figure 4. FSM (state transition diagram) of the MOTOR L and MOTOR R tasks.*

**START task (`starter()` in `main.py`):** Waits for the blue button, then starts the mission.

[![State diagram of the START task]({{ 'figures/fsm_start_task.png' | relative_url }})]({{ 'figures/fsm_start_task.png' | relative_url }})

*Figure 5. FSM (state transition diagram) of the START task.*

### Course Steps (Flow Chart)

This one is not a state diagram. It is the table that S3 RUN steps through, colored by the event that ends each step (see section 1).

[![The 27 course steps]({{ 'figures/course_steps_flowchart.png' | relative_url }})]({{ 'figures/course_steps_flowchart.png' | relative_url }})

*Figure 6. Flow chart of the 27 course steps, colored by what ends each step.*

### Control Block Diagram

This shows how the sensors feed the loops that command the motors. The blue box is the dead-reckoning distance that ends steps.

[![Control block diagram]({{ 'figures/control_block_diagram.png' | relative_url }})]({{ 'figures/control_block_diagram.png' | relative_url }})

*Figure 7. Control block diagram: how requests and measurements become motor commands.*

### Evidence: Three Full-Course Trials

Times come from the class spreadsheet (m:ss, with 0:00 at Romi's first noticeable motion). I read the 12 time columns as CP#0, 1, 2, 3, 4A, 4B, 4C, 4D, 5, 6, 7, 8.

*Table 3. Checkpoint times (m:ss) for the three recorded trials.*

| Checkpoint | Trial 1 (official) | Trial 2 (additional) | Trial 3 (additional) |
|---|---|---|---|
| CP#0 | 0:00 | 0:00 | 0:00 |
| CP#1 | 0:12 | 0:11 | 0:12 |
| CP#2 | 0:21 | 0:21 | 0:22 |
| CP#3 | 1:05 | 1:05 | 1:05 |
| CP#4A | 1:13 | 1:12 | 1:13 |
| CP#4B | 1:17 | 1:16 | 1:17 |
| CP#4C | 1:21 | 1:21 | 1:21 |
| CP#4D | 1:26 | 1:26 | 1:26 |
| CP#5 | 1:35 | 1:35 | 1:34 |
| CP#6 | 1:52 | 1:52 | 1:52 |
| CP#7 | 2:04 | 2:05 | 2:04 |
| CP#8 | 2:17 | 2:17 | 2:17 |
| Cup result | In target | In target | In target |
| Slalom balls off | 0 | 0 | 0 |
| **Final time (with penalties)** | **2:17** | **2:17** | **2:17** |

**What the table shows:** All three trials reached CP#8 and finished in 2:17 with no penalties. At every checkpoint the three trials are within 1 second of each other, so the sequence, which is driven mostly by dead-reckoned distances, repeated closely. This supports that the distance triggers were reliable at the speed and battery voltage they were tuned for. It does not show that they would hold at a different speed, and I did not test that.

---

## 4. Demonstration Videos

All videos are on Google Drive.

### Official Run (Trial 1): Finished CP#8 in 2:17

<iframe src="https://drive.google.com/file/d/1x5Uqxt1mYWYx0gwmLol0H9p_8cOUTUvJ/preview" width="640" height="360" allow="autoplay" allowfullscreen></iframe>

[Open the official run on Drive](https://drive.google.com/file/d/1x5Uqxt1mYWYx0gwmLol0H9p_8cOUTUvJ/view)

**What to watch for:** the lane change near the start, Romi stopping at the garage wall and backing off, the cup being pushed into the dotted circle, one lap around the loop, the gap where Romi spins straight and drives across, the slalom with no balls touched, and the **reverse finish** onto CP#8. When Romi pauses at a corner and makes small corrections, that is the IMU turning it to the exact heading before the next section.

### Additional Trial 2: Finished CP#8 in 2:17

<iframe src="https://drive.google.com/file/d/1GxAPiyMMnG42h4fflsYEK-mbg3oL_4Y1/preview" width="640" height="360" allow="autoplay" allowfullscreen></iframe>

[Open trial 2 on Drive](https://drive.google.com/file/d/1GxAPiyMMnG42h4fflsYEK-mbg3oL_4Y1/view)

**What to watch for:** the same sequence as the official run, with every checkpoint within 1 second of it.

### Additional Trial 3: Finished CP#8 in 2:17

<iframe src="https://drive.google.com/file/d/1Dl8uuAQl0vm4xZrNfzKooMnPiq2N-O6l/preview" width="640" height="360" allow="autoplay" allowfullscreen></iframe>

[Open trial 3 on Drive](https://drive.google.com/file/d/1Dl8uuAQl0vm4xZrNfzKooMnPiq2N-O6l/view)

**What to watch for:** the same sequence again, finishing at 2:17. See Repeatability below for what the three trials show together.

### Repeatability

All three trials finished CP#8 in exactly the same time, 2:17, with the cup in the target and no balls knocked off. The checkpoint times in Table 3 also match closely, within 1 second at every checkpoint (for example, CP#3 was 1:05 in all three trials). Getting the same result three times in a row shows that the run does not depend on luck. Because most sections end after a set distance instead of a timer, each section starts and ends at nearly the same point on every run, and that is what keeps the whole sequence lined up from the first checkpoint to the last.

### What Romi Completed

Romi completed the full course in all three trials, with the cup in the target and zero balls off. Trial 1 is the official run from the Friday demonstration. Trials 2 and 3 are the other two recorded trials, which I recorded before the official run.

### Limitations

- Most of the course runs at one base speed (3.0 rad/s) and the slalom runs at its own slower speed (2.0 rad/s), with a higher line gain (0.08). I tuned the distances for those speeds and for one battery voltage (9.7 V), so other speeds would need retuning.
- Distance is an estimate, so wheel slip can change where a section ends. The line-sensor and bump-switch steps help re-anchor Romi at several points along the way.
- The calibration files belong to this robot and this lighting, so another robot would need its own.
- With `CARRY_ON = True`, a step that fails is skipped instead of stopping the run. This did not happen in the recorded trials, but a failure could go unnoticed unless you read the serial output.

---

[Back to the project repository](https://github.com/akaul1199-69/Romi-Project)
