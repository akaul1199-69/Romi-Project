"""main_proj.py: COPY of main_dbg.py for the term project. Asks which segment to run:
  A = CP#0 to CP#2 (lane change, tighter line follow, stops at CP#2)      uses taskline_proj.py
  B = after the garage to CP#7 (turns, cup, loop, slalom)               uses mission5.py
  C = the whole course: CP#0, lane change, CP#2, garage + wall bump, then B   uses mission5.py (pick start/stop steps)

Runs, from the Nucleo:   exec(open('main_proj.py').read())

Startup order (blocking prompts are allowed here, before the scheduler starts):
  1. hold both motor drivers asleep      2. line-sensor calibration (line_calibration.json)
  3. IMU reset + calibration (imu_calibration.json)      4. build drivers, shares and tasks      5. run the scheduler
  
Tasks (priority 2 runs first): MOTOR L / MOTOR R (wheel-velocity control), LINE (line following + lane change),
USER (serial menu). Timing table is printed on exit (profiler.py).
"""
# DEBUG: the board auto-starts main.py, and Ctrl-C leaves its objects in memory. Free them first.
_g = globals()
for _n in list(_g):
    if _n[:1] != "_":
        del _g[_n]
import gc
gc.collect()
print("free memory:", gc.mem_free())
SEG = input("Segment? A = CP#0 to CP#2, B or C = mission5 steps (C = whole course) : ").strip().upper()
START = 0
END = 99
if SEG == "B" or SEG == "C":
    import mission5
    for _i, _s in enumerate(mission5.STEPS):
        print(_i, _s[0])
    START = int(input("Start at step number (Enter = 0): ").strip() or 0)
    END = int(input("Stop after step number (Enter = run to the end): ").strip() or 99)
    from mission5 import TaskLine
else:
    SEG = "A"
    from taskline_proj import TaskLine
print("Segment", SEG, "start step", START)
import cotask
from time import sleep_ms
from pyb import Pin, Timer, USB_VCP
from taskshare import Share, Queue
from motor_AK import Motor
from encoder import Encoder
from taskmotor import TaskMotor
from taskuser import TaskUser, S6_EXIT
from ClosedLoop import ClosedLoop
from linesensor import N_SAMPLES, TIMER_FREQ
from line_startup import get_line_sensor
from imu_startup import get_imu
from profiler import Profiled, print_profile
from machine import SoftI2C, Pin as MPin

# MEMORY: make the two line-data queues FIRST, while memory is still in one piece (calibration and the IMU
# startup fragment it). Segment B does not log line data, so its queues are tiny.
LINE_INTERVAL_MS = 20    # Line task period
if SEG == "B" or SEG == "C":
    LINE_DURATION_MS = 200
else:
    LINE_DURATION_MS = 10000    # Segment A: same size that worked for CP#0 to CP#2
N_LINE = LINE_DURATION_MS // LINE_INTERVAL_MS + 5    # Line queue size
line_t = Queue("L", N_LINE, name="line_t")
line_cen = Queue("f", N_LINE, name="line_cen")

Pin(Pin.cpu.C8, Pin.OUT_PP).low()    # Left nSLP
Pin(Pin.cpu.B9, Pin.OUT_PP).low()    # Right nSLP

line_sensor = get_line_sensor()    # Calibrate before the scheduler starts

# IMU wiring: SCL = B13, SDA = B14, reset (green wire) = C10. Software I2C because every hardware I2C bus
# on this Nucleo shares pins with the motors or line sensor.
MPin("C10", MPin.OUT, value=1)     # IMU reset (green wire) held high
i2c = SoftI2C(scl=MPin("B13"), sda=MPin("B14"), freq=100_000, timeout=20000)

MPin("C10", MPin.OUT, value=0)    # IMU reset (green wire) held low
sleep_ms(100)
MPin("C10", MPin.OUT, value=1)    # IMU reset released

imu = get_imu(i2c)
gc.collect()

pwm_tim = Timer(2, freq=20_000)    # Motor PWM timer
motor_L = Motor(Pin.cpu.B10, Pin.cpu.C9, Pin.cpu.C8, pwm_tim, 3)
motor_R = Motor(Pin.cpu.B3, Pin.cpu.C6, Pin.cpu.B9, pwm_tim, 2)

enc_tim_L = Timer(3, period=0xFFFF, prescaler=0)
encoder_L = Encoder(enc_tim_L, Pin.cpu.B4, Pin.cpu.B5)
enc_tim_R = Timer(4, period=0xFFFF, prescaler=0)
encoder_R = Encoder(enc_tim_R, Pin.cpu.B6, Pin.cpu.B7)

ser = USB_VCP()

V_SUPPLY = 8.2    # Measured battery voltage on 12/2 (was 9.7 on 11/17). Re-measure and change this if you swap batteries
COUNTS_PER_REV = 1440    # Encoder counts per revolution per wheel
SAMPLE_INTERVAL_MS = 10    # Motor task period
USER_INTERVAL_MS = 10    # User task period
MOTOR_PRIORITY = 2    # Highest priority runs first
LINE_PRIORITY = 1    # Between motors and user
USER_PRIORITY = 0    # Lowest priority
TRIAL_DURATION_MS = 500    # Step test length (shortened to save memory; step tests are not used here)
N = TRIAL_DURATION_MS // SAMPLE_INTERVAL_MS + 5    # Step test queue size

MOTOR_DIR_L = 1    # +1/-1: flips the duty sign so a positive voltage command drives the wheel forward
ENC_SIGN_L = 1    # +1/-1: flips the encoder sign so forward motion reads as positive velocity
MOTOR_DIR_R = 1
ENC_SIGN_R = -1    # Right encoder counts backwards for forward motion (mirrored mounting)

# Position of each item in the per-motor tuple built by make_shares() below (taskuser.py uses the same order).
GO, DONE, TIME_Q, POS_Q, VEL_Q, VOLT_Q, SETPOINT, KP, KI = range(9)

def make_shares(tag):
    return (Share("B", name=tag + "_go"),
            Share("B", name=tag + "_done"),
            Queue("L", N, name=tag + "_t"),
            Queue("f", N, name=tag + "_pos"),
            Queue("f", N, name=tag + "_vel"),
            Queue("f", N, name=tag + "_volt"),
            Share("f", name=tag + "_setpoint"),
            Share("f", name=tag + "_kp"),
            Share("f", name=tag + "_ki"))


left, right = make_shares("L"), make_shares("R")
follow_mode = Share("B", name="follow")    # 0 = step test, 1 = line following
line_go = Share("B", name="line_go")
line_done = Share("B", name="line_done")
line_base = Share("f", name="line_base")
line_kp = Share("f", name="line_kp")

omega_L = Share("f", name="omega_L")    # Measure wheel speed [rad/s]
omega_R = Share("f", name="omega_R")

task_left = TaskMotor(motor_L, encoder_L, *left, ClosedLoop(), V_SUPPLY,
                      COUNTS_PER_REV, TRIAL_DURATION_MS, MOTOR_DIR_L, ENC_SIGN_L,
                      follow=follow_mode, omega_out=omega_L)
task_right = TaskMotor(motor_R, encoder_R, *right, ClosedLoop(), V_SUPPLY,
                       COUNTS_PER_REV, TRIAL_DURATION_MS, MOTOR_DIR_R, ENC_SIGN_R,
                       follow=follow_mode, omega_out=omega_R)
task_line = TaskLine(line_sensor, line_go, line_done, line_base, line_kp,
                     left[SETPOINT], right[SETPOINT], left[GO], right[GO], line_t, line_cen,
                     
                     imu, omega_L, omega_R)
if SEG == "B" or SEG == "C":
    task_line.start_step = START
    task_line.end_step = END
config = {"motor_ms": SAMPLE_INTERVAL_MS, "user_ms": USER_INTERVAL_MS,
          "duration_ms": TRIAL_DURATION_MS, "v_supply": V_SUPPLY,
          "line_ms": LINE_INTERVAL_MS, "line_duration_ms": LINE_DURATION_MS,
          "n_samples": N_SAMPLES, "timer_freq": TIMER_FREQ}
line = (line_go, line_done, line_base, line_kp, line_t, line_cen, follow_mode)
task_user = TaskUser(ser, left, right, config, line)

prof_L = Profiled("MOTOR L", task_left.run(), MOTOR_PRIORITY, SAMPLE_INTERVAL_MS)
prof_R = Profiled("MOTOR R", task_right.run(), MOTOR_PRIORITY, SAMPLE_INTERVAL_MS)
prof_Line = Profiled("LINE", task_line.run(), LINE_PRIORITY, LINE_INTERVAL_MS)
prof_U = Profiled("USER", task_user.run(), USER_PRIORITY, USER_INTERVAL_MS)
profiles = [prof_L, prof_R, prof_Line, prof_U]

for prof in profiles:
    cotask.task_list.append(
        cotask.Task(prof.run(), name=prof.name,
                    priority=prof.priority, period=prof.period_ms, profile=True))

try:
    while task_user.state != S6_EXIT:    # Run until the user exits
        cotask.task_list.pri_sched()
except KeyboardInterrupt:
    pass
finally:
    motor_L.disable()
    motor_R.disable()
    motor_L.set_effort(0)
    motor_R.set_effort(0)
    print("Motors stopped.")

    print_profile(profiles)
