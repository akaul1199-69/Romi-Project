"""main_run.py: WIRE-FREE version of main_proj.py (segment C, the whole course). Copy it to the Nucleo AS main.py.

What it does at power-up (no USB, no PuTTY, no prompts):
  1. loads the SAVED line-sensor calibration (line_calibration.json) and the SAVED IMU calibration (imu_calibration.json)
  2. waits for you to press the blue USER button
  3. waits START_DELAY_MS so your hand is away and Romi is still, then runs the whole course (mission5.py, step 0 to the end)
  4. stops the motors when the mission is done

BEFORE YOU GO WIRE-FREE, calibrate once while plugged in: run main_proj.py, answer "n" at both "Use it? (y/n)" prompts,
and calibrate the line sensor on the real track in the real lighting. That saves the two .json files this file loads.
Between runs: press the black RESET button, put Romi back on CP#0, wait about 10 seconds, press the blue button.

If the line-sensor calibration file is missing or bad, this file does NOT start the run (Romi just sits there).
Ctrl-C over USB stops it; then exec(open('main_proj.py').read()) still works for tethered testing.
"""
import gc
gc.collect()
from mission5 import TaskLine    # MEMORY: import the big mission file FIRST, while memory is still in one piece (main_proj.py does the same). Importing it later gave MemoryError
import cotask
from time import sleep_ms, ticks_ms, ticks_diff
from pyb import Pin, Timer
from taskshare import Share, Queue
from motor_AK import Motor
from encoder import Encoder
from taskmotor import TaskMotor
from ClosedLoop import ClosedLoop
from machine import SoftI2C, Pin as MPin
try:    # Your board names this file linesensor.py (main_proj.py imports it that way); some copies are called line_sensor.py
    from linesensor import LineSensor, check_calibration, ADC_TIMER_ID, TIMER_FREQ, MIN_SPAN
except ImportError:
    from line_sensor import LineSensor, check_calibration, ADC_TIMER_ID, TIMER_FREQ, MIN_SPAN
from line_calibration import load_calibration as load_line_cal, CAL_FILE
from bno055 import BNO055
from imu_calibration import load_calibration as load_imu_cal, IMU_CAL_FILE
from imu_startup import wait_for_status, CAL_WAIT_MS

# ---- Settings for the run: the same values you type into the menu in main_proj.py ----
BASE = 3.0    # Line-following base speed [rad/s]  (menu key b)
LINE_KP = 0.05    # Line Kp [(rad/s)/mm]  (menu key k)
INNER_KP = 0.5    # Inner motor loop Kp  (menu key p)
INNER_KI = 2.0    # Inner motor loop Ki  (menu key i)
V_SUPPLY = 9.7    # Battery voltage [V]. MUST match the value you tested with in main_proj.py (6 cells x about 1.36 V). The lane change is sensitive to this
START_DELAY_MS = 1500    # After the blue button press: wait this long before moving (hand away, Romi still). Time starts when Romi first moves
ARM_DELAY_MS = 1000    # Ignore the button for this long after the program starts
START_STEP = 0    # Mission step to start at (0 = CP#0)
END_STEP = 99    # Stop after this step (99 = run to the end)

# MEMORY: make the two line-data queues FIRST, while memory is still in one piece.
LINE_INTERVAL_MS = 20    # Line task period
N_LINE = 200 // LINE_INTERVAL_MS + 5    # Tiny queues: the whole-course run does not log line data
line_t = Queue("L", N_LINE, name="line_t")
line_cen = Queue("f", N_LINE, name="line_cen")

Pin(Pin.cpu.C8, Pin.OUT_PP).low()    # Left nSLP: motor drivers asleep
Pin(Pin.cpu.B9, Pin.OUT_PP).low()    # Right nSLP

# ---- Line sensor: load the SAVED calibration (no prompts) ----
ready = True
line_sensor = LineSensor(Timer(ADC_TIMER_ID, freq=TIMER_FREQ))
cal = load_line_cal(CAL_FILE, line_sensor.n)
if cal is None or check_calibration(cal["black"], cal["white"], MIN_SPAN, line_sensor.n):
    print("No valid saved line calibration: NOT starting. Run main_proj.py plugged in and calibrate.")
    ready = False
else:
    line_sensor.set_calibration(cal["black"], cal["white"], MIN_SPAN)

# ---- IMU: load the SAVED calibration (no prompts) ----
i2c = SoftI2C(scl=MPin("B13"), sda=MPin("B14"), freq=100_000, timeout=20000)
MPin("C10", MPin.OUT, value=1)     # IMU reset (green wire) held high
MPin("C10", MPin.OUT, value=0)    # IMU reset (green wire) held low
sleep_ms(100)
MPin("C10", MPin.OUT, value=1)    # IMU reset released
sleep_ms(700)    # BNO055 boot time
imu = BNO055(i2c)
if imu.chip_id() != BNO055.CHIP_ID_VALUE:
    print("BNO055 not found: NOT starting.")
    ready = False
imu.configure()
imu_cal = load_imu_cal(IMU_CAL_FILE, BNO055.PROFILE_LEN)
if imu_cal is None:
    print("No valid saved IMU calibration: NOT starting. Run main_proj.py plugged in and calibrate.")
    ready = False
else:
    imu.write_profile(imu_cal["profile"])
    if not wait_for_status(imu, CAL_WAIT_MS):
        print("IMU status 3 not reached; going on anyway (it reads relative heading).")
gc.collect()

pwm_tim = Timer(2, freq=20_000)    # Motor PWM timer
motor_L = Motor(Pin.cpu.B10, Pin.cpu.C9, Pin.cpu.C8, pwm_tim, 3)
motor_R = Motor(Pin.cpu.B3, Pin.cpu.C6, Pin.cpu.B9, pwm_tim, 2)

enc_tim_L = Timer(3, period=0xFFFF, prescaler=0)
encoder_L = Encoder(enc_tim_L, Pin.cpu.B4, Pin.cpu.B5)
enc_tim_R = Timer(4, period=0xFFFF, prescaler=0)
encoder_R = Encoder(enc_tim_R, Pin.cpu.B6, Pin.cpu.B7)

COUNTS_PER_REV = 1440    # Encoder counts per revolution per wheel
SAMPLE_INTERVAL_MS = 10    # Motor task period
MOTOR_PRIORITY = 2    # Highest priority runs first
LINE_PRIORITY = 1
START_PRIORITY = 0
TRIAL_DURATION_MS = 500    # Step test length (not used here; keeps the motor task the same as in main_proj.py)
N = TRIAL_DURATION_MS // SAMPLE_INTERVAL_MS + 5    # Step test queue size

MOTOR_DIR_L = 1
ENC_SIGN_L = 1
MOTOR_DIR_R = 1
ENC_SIGN_R = -1    # Right encoder counts backwards for forward motion (mirrored mounting)

GO, DONE, TIME_Q, POS_Q, VEL_Q, VOLT_Q, SETPOINT, KP, KI = range(9)    # Same order as main_proj.py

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
omega_L = Share("f", name="omega_L")    # Measured wheel speed [rad/s]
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
task_line.start_step = START_STEP
task_line.end_step = END_STEP

btn = Pin(Pin.cpu.C13, Pin.IN)    # Blue USER button (B1): reads 0 while pressed

def starter():
    """Waits for the blue button, then does what the 'f' key does in the menu, then waits for the mission to end."""
    t0 = ticks_ms()
    while ticks_diff(ticks_ms(), t0) < ARM_DELAY_MS:
        yield
    if not ready:    # A calibration is missing: never start
        while True:
            yield
    while btn.value() == 0:    # If the button is already down, wait for it to be released
        yield
    while True:    # Wait for a press that lasts about 50 ms (ignores a bounce)
        while btn.value() == 1:
            yield
        t1 = ticks_ms()
        while btn.value() == 0 and ticks_diff(ticks_ms(), t1) < 50:
            yield
        if btn.value() == 0:
            break
    print("Blue button: starting in", START_DELAY_MS, "ms")
    t2 = ticks_ms()
    while ticks_diff(ticks_ms(), t2) < START_DELAY_MS:
        yield
    follow_mode.put(1)    # 1 = line following
    for motor in (left, right):
        motor[SETPOINT].put(0)
        motor[KP].put(INNER_KP)
        motor[KI].put(INNER_KI)
    line_base.put(BASE)
    line_kp.put(LINE_KP)
    left[GO].put(1)
    right[GO].put(1)
    line_go.put(1)
    while line_done.get() == 0:    # The mission runs
        yield
    print("Mission over, status", line_done.get())
    while True:    # Done: motors are off (the mission stopped them)
        yield

cotask.task_list.append(cotask.Task(task_left.run(), name="MOTOR L", priority=MOTOR_PRIORITY, period=SAMPLE_INTERVAL_MS))
cotask.task_list.append(cotask.Task(task_right.run(), name="MOTOR R", priority=MOTOR_PRIORITY, period=SAMPLE_INTERVAL_MS))
cotask.task_list.append(cotask.Task(task_line.run(), name="LINE", priority=LINE_PRIORITY, period=LINE_INTERVAL_MS))
cotask.task_list.append(cotask.Task(starter(), name="START", priority=START_PRIORITY, period=10))

try:
    while True:
        cotask.task_list.pri_sched()
except KeyboardInterrupt:
    pass
finally:
    motor_L.disable()
    motor_R.disable()
    motor_L.set_effort(0)
    motor_R.set_effort(0)
    print("Motors stopped.")
