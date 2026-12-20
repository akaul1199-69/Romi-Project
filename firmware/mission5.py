"""taskmission.py: SEGMENT B. Start on the vertical line just below the garage, facing it (south).
Cross line -> turn left 90 -> follow stub -> push cup -> back to the cross -> turn right 90 -> down to CP#3 corner ->
turn right 90 -> bottom line + one loop lap -> gap -> slalom -> U-turn -> stop at CP#7 (end of the line).

VERSION 11: the whole course in one list. Steps 0-3 = CP#0 to the end of the CP#2 line (line follow, lane change),
steps 4-8 = garage and wall bump, steps 9+ = the old segment B.

Same constructor and Share interface as taskline_proj.TaskLine, so main_proj.py can use either one.
Sign convention in this file (matches the working lane change): TURN +deg = turn to the Romi's RIGHT, -deg = LEFT.
All distances are in mm, measured with the wheel encoders (odometry).
"""
from time import ticks_ms, ticks_diff, ticks_us
from math import pi
from pyb import Pin

print("mission5 version 24: never stops on a failure (CARRY_ON), line lost no longer stops Romi; slalom by distance; reverse finish 24-26, gap spin aims GAP_OVER_DEG past straight (LOOP_MM left as found, 1182)")

DONE_SUCCEEDED = 1
DONE_FAILED = 2
S_INIT = 1
S_IDLE = 2
S_RUN = 3
S_PAUSE = 4
S_END = 5

MAX_SP = 50
WHEEL_R = 0.035    # [m]
IMU_SIGN = -1    # Same flip as the working lane change
KP_W = 2.0    # Yaw-rate gain used while driving straight
DELTA_MAX = 2.0

# ---- Track geometry from game-track.pdf (mm). TUNE after the first runs ----
SENS_OFF = 80    # Sensor array distance ahead of the wheel axle [mm] (used to centre the wheels on the cross)
CORNER_MM = 122    # Cross -> CP#3 corner along the vertical line
BOTTOM_MM = 476    # CP#3 corner -> CP#4A (bottom of the loop)
LOOP_MM = 1182    # One lap of the loop, 2 * pi * R(200)
GAP_MM = 152    # Gap between the loop bottom and the CP#5 line
GAP_BLIND_MM = 110    # GAP FIX: after straightening, drive this far ignoring the line sensor so it cannot stop on the loop line. TUNE: longer if it still stops on the loop line, shorter if it drives past CP#5
PUSH_MM = 388    # Straight drive from the turning spot to carry the cup into the dotted circle (from the track drawing; TUNE)
REV_WEST_MM = 370    # CP#7 -> CP#8, part 1: reverse straight this far (toward CP#8, horizontally). ESTIMATE from the track drawing: measure the real CP#7-to-CP#8 horizontal distance and TUNE
REV_NORTH_MM = 290    # CP#7 -> CP#8, part 2: after turning right 90, reverse this far (vertically). ESTIMATE: measure the real vertical distance and TUNE
SLALOM_BASE = 2.0    # Line-following base speed [rad/s] used only in the slalom step (tested working 12/5)
SLALOM_KP = 0.08    # Line Kp [(rad/s)/mm] used only in the slalom step (tested working 12/5)
SLALOM_MM = 1800    # Slalom step ends by distance (the line-lost check never fired at CP#7). Starts at the line after the gap and ends about 100 mm BEFORE the CP#7 dot, on the last straight piece. ESTIMATE: tune. Stops too early -> raise it. "line lost" FAIL near CP#7 -> lower it
END_ARM_MM = 1500    # Do not accept "line ended" before this much slalom + U-turn has been driven
END_EXTRA_MM = 85    # (was SENS_OFF - 30, tuned for the old line-lost stop; now the slalom ends about 100 mm before the dot, so drive about 85 mm more) # Extra forward travel after the line ends so the chassis covers the CP#7 dot

# ---- CP#0 to CP#2 (steps 0-3): same lane change and numbers as taskline_proj.py (segment A) ----
TRIGGER_MS = 2000    # Line following time before the lane change
D_LANE = 0.200    # Neighboring line spacing [m]
SIGMA = 1    # +1 = same direction as the working segment A lane change
W0 = 0.5    # Lane change yaw-rate request [rad/s]
PSI_MAX = 1.0    # Abort the lane change if the heading error exceeds this [rad]
TIMEOUT_MS = 5000    # Max time leaving + turning back
WHITE_TOTAL = 0.3    # Sensor total below this = white background
LANE_LINE_TOTAL = 1.5    # Sensor total above this = the new line is under the array
STOP_MM = 2085    # Path length from CP#0 to CP#2 [mm]. After this, a "line ended" is accepted (the line ends at the garage)

# ---- Garage + wall bump (steps 4-8). TUNE all three from the real track ----
GARAGE_IN_MM = 150    # Drive this far south into the garage from the end of the CP#2 line
WALL_MAX_MM = 550    # Safety: give up if no bump switch is pressed after this far
BACK_MM = 25    # Back away from the wall after the bump
GAP_OVER_DEG = 2.0    # After the loop, spin this many degrees PAST straight (same direction it is turning), then hold that heading. 0 = old behaviour
GARAGE_TOL = 0.015    # Garage turns and the align step count as done within this heading error [rad] (about 0.9 degrees; the normal turn uses TURN_TOL, 2.9 degrees)
GARAGE_TURN_MS = 3000    # If a garage turn cannot settle that tightly in this time, it carries on anyway instead of failing
BUMP_W = 2.0    # Wheel speed while driving at the wall [rad/s] (slower than DRIVE_W so the hit is gentle)

# ---- Driving settings ----
DRIVE_W = 3.0    # Wheel speed for straight moves [rad/s]
KH = 2.0    # Heading-hold gain [(rad/s)/rad]
KT = 3.0    # Turn: yaw-rate request per radian of heading error
TURN_W = 1.5    # Turn: largest yaw-rate request [rad/s]
KP_T = 3.0    # Turn: yaw-rate gain (6 oscillated in simulation; 3 is the same loop gain family as the lane change)
DELTA_T = 3.0    # Turn: largest wheel correction [rad/s]
TURN_TOL = 0.05    # Turn finished when heading error is below this [rad] (about 3 degrees)
TURN_MS = 6000    # Turn timeout
PAUSE_MS = 250    # Wheels stopped between steps
LINE_SEEN = 1.0    # Sensor total that counts as "a line is under the array"
CENTER_MM = 50    # After the bar is seen, keep rolling this far in ONE smooth motion, then stop and turn (50 mm = about 2 inches)
CROSS_DIST_MM = 0    # 0 = find the bar with the sensor. If >0: ignore the sensor and follow the line this far (mm) from where you place the Romi's sensor
CROSS_CH = 10    # Cross bar = at least this many of the 13 channels dark...
CROSS_W = 0.5    # ...where "dark" means weight at or above this (completely_black needed all 13 at 0.8: too strict)

# ---- Line follower (same as taskline_proj) ----
KD = 0.004
CORR_MAX = 3.0
SLOW_GAIN = 0.35
SLOW_C = 15.0
LOST_END_MS = 150    # Line gone this long = the line has ended
LOST_FAIL_MS = 600000    # (was 600) Effectively never: Romi keeps driving on its last steering when the line is lost, until the step ends by distance
CARRY_ON = True    # True = a failure (cross not found, timeout, wall not found, ...) prints a WARNING and goes on to the next step. False = old behaviour, stop the run

# name, kind, argument
STEPS = (
    ("CP#0: follow line", "F_TIME", TRIGGER_MS),
    ("lane change: leave", "LEAVE", 0),
    ("lane change: return", "RETURN", 0),
    ("follow line to garage", "F_DIST", 1830),
    ("align to garage (IMU)", "ALIGN", 90),
    ("garage: drive in", "DRIVE", GARAGE_IN_MM),
    ("garage: turn right 90", "TURNG", 90),
    ("drive to wall", "D_BUMP", WALL_MAX_MM),
    ("back off wall", "DRIVE", -BACK_MM),
    ("garage: turn left 90", "TURNG", -90),
    ("find cross", "F_DIST" if CROSS_DIST_MM > 0 else "F_CROSS", CROSS_DIST_MM if CROSS_DIST_MM > 0 else 200),
    ("(rolled in step 9)", "SKIP", 0),
    ("turn left 90", "TURNG", -91),    # 91 on purpose: the robot stops about 1 degree short
    ("mark", "MARK", 0),
    ("(straight, no line follow)", "SKIP", 0),
    ("push cup", "DRIVE", PUSH_MM),
    ("back to cross", "D_MARK", 0),
    ("turn right 90", "TURN", 90),
    ("down to corner", "F_DIST", CORNER_MM),
    ("turn right 90", "TURN", 90),
    ("bottom line + loop", "F_DIST", BOTTOM_MM + LOOP_MM),
    ("cross the gap", "D_LINE", GAP_MM + 100),
    ("slalom to CP#7", "F_DIST", SLALOM_MM),
    ("cover CP#7", "DRIVE", END_EXTRA_MM),
    ("reverse toward CP#8", "DRIVE", -REV_WEST_MM),
    ("turn right 90 (facing south)", "TURNG", 90),
    ("reverse north onto CP#8", "DRIVE", -REV_NORTH_MM),
)


class TaskLine:
    def __init__(self, sensor, go, done, base, kp, left_sp, right_sp,
                 left_go, right_go, time_q, cen_q, imu, omega_L, omega_R):
        self.sensor = sensor
        self.go = go
        self.done = done
        self.base = base
        self.kp = kp
        self.left_sp = left_sp
        self.right_sp = right_sp
        self.left_go = left_go
        self.right_go = right_go
        self.time_q = time_q
        self.cen_q = cen_q
        self.imu = imu
        self.omega_L = omega_L
        self.omega_R = omega_R
        self.end_step = 99    # main_proj.py can set this to stop after a given step
        self.start_step = 0    # main_proj.py can set this to start part-way through the list
        self.state = S_INIT
        self.i = 0
        self.base_val = 0
        self.kp_val = 0
        self.dist = 0.0
        self.odo_us = 0
        self.dist0 = 0.0
        self.mark = 0.0
        self.t0 = 0
        self.pause_t = 0
        self.h_ref = 0.0
        self.f_us = 0
        self.prev_c = 0.0
        self.has_c = False
        self.dfilt = 0.0
        self.lost_us = 0
        self.ok = 0
        self.pn = 0
        self.cross_d = None
        self.bump_l = Pin(Pin.cpu.C7, Pin.IN, Pin.PULL_UP)    # left bump switch (0 = pressed)
        self.bump_r = Pin(Pin.cpu.B1, Pin.IN, Pin.PULL_UP)    # right bump switch (0 = pressed)
        self.h_start = None    # Heading at CP#0 (set when the mission starts at step 0); ALIGN needs it
        self.d_hat = 0.0    # Lane change: lateral displacement estimate [m]
        self.last_us = 0
        self.man_t0 = 0
        self.h_lane = 0.0
        self.seen_white = False
        self.gap_ref = None    # Heading the gap step actually aims for (straight + GAP_OVER_DEG)
        self.h_gap = None    # GAP FIX: heading while entering the bottom line, used as the straight heading after the lap
        self.aligned = False    # GAP FIX: True once Romi has turned to that straight heading

    def _clamp(self, v):
        return max(-MAX_SP, min(MAX_SP, v))

    def _stop(self, result):
        self.left_sp.put(0)
        self.right_sp.put(0)
        self.left_go.put(0)
        self.right_go.put(0)
        self.done.put(result)
        self.state = S_END

    def _odo(self):
        now = ticks_us()
        dt = ticks_diff(now, self.odo_us) / 1_000_000
        self.odo_us = now
        if 0 < dt < 0.2:
            self.dist += WHEEL_R / 2 * (self.omega_L.get() + self.omega_R.get()) * dt

    def _imu(self):
        rate, h = self.imu.read()
        return IMU_SIGN * rate, IMU_SIGN * h

    def _yaw(self, base, w_sp, rate, kp, dmax):
        d = max(-dmax, min(dmax, kp * (w_sp - rate)))    # + = turn right
        self.left_sp.put(self._clamp(base - d))
        self.right_sp.put(self._clamp(base + d))

    def _follow(self, c):
        now = ticks_us()
        dt = ticks_diff(now, self.f_us) / 1_000_000
        self.f_us = now
        if dt <= 0 or dt > 0.2:
            dt = 0.02
        if self.has_c:
            self.dfilt = 0.7 * self.dfilt + 0.3 * (c - self.prev_c) / dt
        else:
            self.dfilt = 0.0
        self.prev_c = c
        self.has_c = True
        corr = max(-CORR_MAX, min(CORR_MAX, self.kp_val * c + KD * self.dfilt))
        b = self.base_val * (1 - SLOW_GAIN * min(abs(c) / SLOW_C, 1))
        self.left_sp.put(self._clamp(b - corr))
        self.right_sp.put(self._clamp(b + corr))

    def _begin(self, i):
        if i >= len(STEPS):
            print("MISSION DONE, distance [mm]", round(self.dist * 1000))
            self._stop(DONE_SUCCEEDED)
            return
        self.i = i
        print("STEP", i, STEPS[i][0])
        self.dist0 = self.dist
        self.t0 = ticks_ms()
        self.h_ref = self._imu()[1]
        if STEPS[i][0] == "bottom line + loop":    # GAP FIX: remember the straight heading along the bottom line
            self.h_gap = self.h_ref
        self.aligned = False    # GAP FIX
        self.gap_ref = None
        if i == 0:
            self.h_start = self.h_ref
        if STEPS[i][1] == "LEAVE":    # Lane change starts: remember the heading and the time
            self.d_hat = 0.0
            self.last_us = ticks_us()
            self.man_t0 = ticks_ms()
            self.h_lane = self.h_ref
        if STEPS[i][1] == "RETURN":
            self.seen_white = False
        if STEPS[i][0] == "slalom to CP#7":    # The slalom uses its own tested speed and gain, whatever the menu says
            self.base_val = SLALOM_BASE
            self.kp_val = SLALOM_KP
        self.has_c = False
        self.lost_us = 0
        self.ok = 0
        self.cross_d = None
        self.f_us = ticks_us()
        self.state = S_RUN

    def _next(self):
        if self.i >= self.end_step:
            print("STOPPED after step", self.i, "dist [mm]", round(self.dist * 1000))
            self._stop(DONE_SUCCEEDED)
            return
        if STEPS[self.i][1] in ("F_TIME", "LEAVE", "RETURN"):    # Lane change is one continuous motion: no stop between these steps
            self._begin(self.i + 1)
            return
        self.left_sp.put(0)
        self.right_sp.put(0)
        self.pause_t = ticks_ms()
        self.state = S_PAUSE

    def _fail(self, why):
        if CARRY_ON:
            print("WARNING in step", self.i, STEPS[self.i][0], "-", why, "- carrying on, dist [mm]", round(self.dist * 1000))
            self._next()
            return
        print("FAIL in step", self.i, STEPS[self.i][0], "-", why, "dist [mm]", round(self.dist * 1000))
        self._stop(DONE_FAILED)

    def _step(self):
        name, kind, a = STEPS[self.i]
        sd = (self.dist - self.dist0) * 1000    # mm driven in this step
        if kind == "MARK":
            self.mark = self.dist
            self._next()
        elif kind == "SKIP":
            if self.i >= self.end_step:
                self._next()
            else:
                self._begin(self.i + 1)
        elif kind == "F_CROSS" or kind == "F_END" or kind == "F_DIST" or kind == "F_TIME" or kind == "F_ABS":
            if self.cross_d is not None:    # Bar already seen: keep rolling straight, no stop, then finish the step
                rate, h = self._imu()
                psi = (h - self.h_ref + pi) % (2 * pi) - pi
                if (self.dist - self.cross_d) * 1000 >= CENTER_MM:
                    self._next()
                else:
                    self._yaw(DRIVE_W, max(-0.5, min(0.5, -KH * psi)), rate, KP_W, DELTA_MAX)
                return
            c = self.sensor.read()
            self.pn += 1    # DEBUG
            if kind == "F_CROSS" and self.pn % 4 == 0:    # DEBUG
                print("  total", round(self.sensor.total, 1), "mm", round(sd))    # DEBUG
            if kind == "F_CROSS" and sum(1 for x in self.sensor.w if x >= CROSS_W) >= CROSS_CH:
                print("  CROSS SEEN at mm", round(sd), "total", round(self.sensor.total, 1))    # DEBUG
                self.cross_d = self.dist
            elif kind == "F_CROSS" and sd > a:
                self._fail("cross not found")
            elif kind == "F_DIST" and sd >= a:
                self._next()
            elif kind == "F_TIME" and ticks_diff(ticks_ms(), self.t0) >= a:
                self._next()
            elif c is None:
                if self.lost_us == 0:
                    self.lost_us = ticks_us()
                lost = ticks_diff(ticks_us(), self.lost_us) // 1000
                if kind == "F_END" and sd >= a and lost >= LOST_END_MS:
                    self._next()
                elif kind == "F_ABS" and self.dist * 1000 >= a and lost >= LOST_END_MS:    # Line ended after CP#2
                    print("  line ended, total distance [mm]", round(self.dist * 1000))
                    self._next()
                elif lost >= LOST_FAIL_MS:
                    self._fail("line lost")
            else:
                self.lost_us = 0
                self._follow(c)
        elif kind == "DRIVE" or kind == "D_MARK" or kind == "D_LINE" or kind == "D_BUMP":
            rate, h = self._imu()
            ref = self.h_ref
            if kind == "D_LINE" and self.h_gap is not None:    # GAP FIX: hold the straight heading, not the heading it left the loop with
                ref = self.h_gap
            if kind == "D_LINE" and self.gap_ref is not None:    # Aim a little past straight (set on the first tick below)
                ref = self.gap_ref
            psi = (h - ref + pi) % (2 * pi) - pi
            if kind == "D_LINE" and not self.aligned:    # GAP FIX: first spin in place until the heading is straight
                if self.gap_ref is None:    # First tick: aim GAP_OVER_DEG past straight, in the direction Romi has to turn
                    s = 1 if ((ref - h + pi) % (2 * pi) - pi) > 0 else -1
                    self.gap_ref = ref + s * GAP_OVER_DEG * pi / 180
                    ref = self.gap_ref
                    psi = (h - ref + pi) % (2 * pi) - pi
                    print("  gap: turning", round(-psi * 180 / pi, 1), "deg (includes", GAP_OVER_DEG, "past straight)")
                err = -psi
                if abs(err) < GARAGE_TOL and abs(rate) < 0.1:    # Tight tolerance (about 1 degree)
                    self.ok += 1
                else:
                    self.ok = 0
                timed_out = ticks_diff(ticks_ms(), self.t0) > TURN_MS
                if self.ok >= 3 or (timed_out and abs(err) < 0.1):    # On timeout, carry on if within about 6 degrees
                    print("  gap: straight, error [deg]", round(err * 180 / pi, 1))
                    self.aligned = True
                    self.ok = 0
                    self.dist0 = self.dist    # The blind distance counts from here
                elif timed_out:
                    self._fail("gap straighten timeout, error [deg] " + str(round(err * 180 / pi, 1)))
                else:
                    wt = max(-TURN_W, min(TURN_W, KT * err))
                    self._yaw(0, wt, rate, KP_T, DELTA_T)
                return
            w = max(-0.5, min(0.5, -KH * psi))
            if kind == "D_MARK":
                v = -DRIVE_W
                finished = (self.dist - self.mark) * 1000 <= 0
            elif kind == "D_LINE":
                v = DRIVE_W
                self.sensor.read_raw()
                self.sensor.weights()
                finished = sd >= GAP_BLIND_MM and self.sensor.total >= LINE_SEEN    # GAP FIX: ignore the line sensor for the first GAP_BLIND_MM
                if finished:
                    print("  gap: line seen at mm", round(sd))
                if not finished and sd >= a:
                    self._fail("line not found")
                    return
            elif kind == "D_BUMP":
                v = BUMP_W
                hit_l = self.bump_l.value() == 0
                hit_r = self.bump_r.value() == 0
                if hit_l or hit_r:
                    self.ok += 1    # Must read pressed on 2 ticks in a row
                else:
                    self.ok = 0
                finished = self.ok >= 2
                if finished:
                    print("  BUMP: left", hit_l, "right", hit_r, "at mm", round(sd))
                elif sd >= a:
                    self._fail("wall not found")
                    return
            else:
                v = DRIVE_W if a >= 0 else -DRIVE_W
                finished = sd * (1 if a >= 0 else -1) >= abs(a)
            if finished:
                self._next()
            else:
                self._yaw(v, w, rate, KP_W, DELTA_MAX)
        elif kind == "LEAVE":
            rate, h = self._imu()
            self._yaw(self.base_val, SIGMA * W0, rate, KP_W, DELTA_MAX)
            now = ticks_us()
            dt = ticks_diff(now, self.last_us) / 1_000_000
            self.last_us = now
            psi = (h - self.h_lane + pi) % (2 * pi) - pi
            v_hat = WHEEL_R / 2 * (self.omega_L.get() + self.omega_R.get())
            self.d_hat += v_hat * psi * dt
            if SIGMA * self.d_hat >= D_LANE / 2:
                self.seen_white = False
                self._next()
            elif ticks_diff(ticks_ms(), self.man_t0) >= TIMEOUT_MS:
                self._fail("lane change leave timeout")
            elif abs(psi) > PSI_MAX:
                self._fail("lane change leave: heading error too big, psi " + str(round(psi, 2)))
        elif kind == "RETURN":
            rate, h = self._imu()
            self._yaw(self.base_val, -SIGMA * W0, rate, KP_W, DELTA_MAX)
            self.sensor.read_raw()
            self.sensor.weights()
            psi = (h - self.h_lane + pi) % (2 * pi) - pi
            if self.sensor.total < WHITE_TOTAL:
                self.seen_white = True
            elif self.seen_white and self.sensor.total >= LANE_LINE_TOTAL:
                self._next()
                return
            if ticks_diff(ticks_ms(), self.man_t0) >= TIMEOUT_MS:
                self._fail("lane change return timeout")
            elif abs(psi) > PSI_MAX:
                self._fail("lane change return: heading error too big, psi " + str(round(psi, 2)))
        elif kind == "ALIGN":    # Spin in place to (heading at CP#0) + a degrees, using the IMU. Skipped if the run did not start at step 0
            if self.h_start is None:
                print("  align: skipped (run did not start at step 0)")
                self._next()
                return
            rate, h = self._imu()
            err = (a * pi / 180 - (h - self.h_start) + pi) % (2 * pi) - pi
            if abs(err) < GARAGE_TOL and abs(rate) < 0.1:
                self.ok += 1
            else:
                self.ok = 0
            if self.ok >= 3 or ticks_diff(ticks_ms(), self.t0) > GARAGE_TURN_MS:
                print("  aligned, error [deg]", round(err * 180 / pi, 1))
                self._next()
            else:
                wt = max(-TURN_W, min(TURN_W, KT * err))
                self._yaw(0, wt, rate, KP_T, DELTA_T)
        elif kind == "TURNG":    # Garage turn: tight tolerance; if it cannot settle in GARAGE_TURN_MS it carries on anyway
            rate, h = self._imu()
            psi = (h - self.h_ref + pi) % (2 * pi) - pi
            err = a * pi / 180 - psi
            if abs(err) < GARAGE_TOL and abs(rate) < 0.1:
                self.ok += 1
            else:
                self.ok = 0
            if self.ok >= 3 or ticks_diff(ticks_ms(), self.t0) > GARAGE_TURN_MS:
                print("  garage turn done, error [deg]", round(err * 180 / pi, 1))
                self._next()
            else:
                wt = max(-TURN_W, min(TURN_W, KT * err))
                self._yaw(0, wt, rate, KP_T, DELTA_T)
        elif kind == "TURN":
            rate, h = self._imu()
            psi = (h - self.h_ref + pi) % (2 * pi) - pi
            err = a * pi / 180 - psi
            self.pn += 1    # DEBUG
            if self.pn % 10 == 0:    # DEBUG
                print("  turn: err [deg]", round(err * 180 / pi), "rate", round(rate, 2), "wheels", round(self.left_sp.get(), 1), round(self.right_sp.get(), 1))    # DEBUG
            if abs(err) < TURN_TOL and abs(rate) < 0.1:
                self.ok += 1
            else:
                self.ok = 0
            if self.ok >= 3:
                print("  turned, error [deg]", round(err * 180 / pi, 1))
                self._next()
            elif ticks_diff(ticks_ms(), self.t0) > TURN_MS:
                self._fail("turn timeout, error [deg] " + str(round(err * 180 / pi, 1)))
            else:
                w = max(-TURN_W, min(TURN_W, KT * err))
                self._yaw(0, w, rate, KP_T, DELTA_T)

    def run(self):
        while True:
            st = self.state
            if st == S_INIT:
                self.go.put(0)
                self.done.put(0)
                self.state = S_IDLE
            elif st == S_IDLE:
                if self.go.get():
                    self.base_val = self.base.get()
                    self.kp_val = self.kp.get()
                    self.dist = 0.0
                    self.mark = 0.0
                    self.odo_us = ticks_us()
                    self._begin(self.start_step)
            elif st == S_END:
                if not self.go.get():    # The user has printed the data
                    self.done.put(0)
                    self.state = S_IDLE
            elif not self.go.get():    # Abort from the user
                self.left_sp.put(0)
                self.right_sp.put(0)
                self.state = S_IDLE
            elif st == S_PAUSE:
                if ticks_diff(ticks_ms(), self.pause_t) >= PAUSE_MS:
                    self._begin(self.i + 1)
            elif st == S_RUN:
                self._odo()
                self._step()
            yield self.state
