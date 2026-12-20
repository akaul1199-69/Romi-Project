"""
Title: taskmotor 
Last Updated: 11/4
By: Deja Jones
Purpose: 
    Controls each wheels speed and shares the information with the other files. 
    Returns data so the user can check if the chosen settings are working.
Update:
    Optimizing/simplifying, adding comments.
    - Correcting indent issue on line 86-88
    - Added comments for organization and improved readability
"""
# IMPORTS
from time import ticks_ms, ticks_diff
from math import pi
from ClosedLoop import volts_to_duty

# STATES
S1_INIT = 1    # Initialize: Disable motors and reset shares 
S2_IDLE = 2    # Wait for the user to start
S3_COLLECT = 3    # Run the control loop and log data for the step test
S4_FINISHED = 4    # Stop motors and print final data 

# TO DONE SHARE
DONE_SUCCEEDED = 1    # Full trial ran successfully
DONE_FAILED = 2    # Trial failed


class TaskMotor:
    def __init__(self, motor, encoder, go, done, time_q, pos_q, vel_q, volt_q,
                 setpoint, kp, ki, controller, V_SUPPLY, COUNTS_PER_REV,
                 TRIAL_DURATION_MS=1000, motor_dir=1, enc_sign=1, follow=None, omega_out=None):
        # Hardware objects
        self.motor = motor
        self.encoder = encoder
        
        # Shares with taskuser
        self.go = go    # Share user -> motor (1 = run, 0 = stop)
        self.done = done    # Share motor -> user (1 = data ready)

        # Data Queues from step test 
        self.time_q = time_q    # Queues motor -> user: Times since the trial started
        self.pos_q = pos_q    # Wheel position [rad]
        self.vel_q = vel_q    # Wheel velocity [rad/s]
        self.volt_q = volt_q    # Voltage command [V]
       
       # Settings Shares from usertask
        self.setpoint = setpoint    # Shares user -> motor
        self.kp = kp    # Proportional gain [rad/s]
        self.ki = ki    # Integral gain [V/rad]
        self.follow = follow    # Share, 1 = line following (same for both motors), None = not used
        self.following = 0    # Copy of follower, read once at the start of a run

        # Controller and electrical limits
        self.contr = controller
        self.V_SUPPLY = V_SUPPLY    # Measured from battery [V]
        self.TRIAL_DURATION_MS = TRIAL_DURATION_MS    # Step test duration [ms]

        # Direction and Sign Conversion
        self.motor_dir = motor_dir    # (+) is forward (-) is backwards
        self.enc_sign = enc_sign    # Encoder follows motor sign 
        self.counts_to_rad = enc_sign * 2 * pi / COUNTS_PER_REV    # Converts counts to radians

        # Initial state and iterable variables
        self.state = S1_INIT
        self.trial_start = 0
        self.sp = 0
        self.kp_val = 0
        self.ki_val = 0
        
        self.omega_out = omega_out    # Share motor -> taskline; measured wheel speed [rad/s], None = not used

    # Generator
    def run(self):
        """Generator: each next() runs ONE pass of the state machine."""
        while True:    # Loop forever; each pass = one state's work
            
            # S1_INIT
            if self.state == S1_INIT:
                self.motor.disable()    # Motors off
                # If being shared with task line read zero motor speed
                if self.omega_out is not None:    
                    self.omega_out.put(0)    
                self.go.put(0)    # Clear any leftover go command
                self.done.put(0)    # Clear any leftover done status
                self.state = S2_IDLE    # Setup finished; wait for a run
 
            # S2_IDLE
            elif self.state == S2_IDLE:
                if self.go.get():    # Wait for user input
                    # Get current settings
                    self.sp = self.setpoint.get()    # Target speed [rad/s]
                    self.kp_val = self.kp.get()    # Proportional gain 
                    self.ki_val = self.ki.get()    # Integral gain 
                    
                    # Set up the line follwer
                    self.following = self.follow.get() if self.follow is not None else 0
                    self.contr.reset()    # Update integrator to reset error
                    self.encoder.zero()    # Start position at 0 for this run
                    # Empty the queues from any previous run
                    self.time_q.clear()    
                    self.pos_q.clear()
                    self.vel_q.clear()
                    self.volt_q.clear()
                    self.motor.enable()    # Turn the motor driver on
                    self.trial_start = ticks_ms()    # Record when the run begins
                    self.state = S3_COLLECT    # Go to next state to run control loop
                    
            # S3_COLLECT
            elif self.state == S3_COLLECT:
                t_ms = ticks_diff(ticks_ms(), self.trial_start)    # Keep time since the run began [ms]
                
                # User aborted and disable motors
                if not self.go.get():    
                    self.motor.disable()    
                    if self.omega_out is not None:
                        self.omega_out.put(0)    # Report zero speed
                    self.state = S2_IDLE    # Back to waiting
                elif not self.following and t_ms >= self.TRIAL_DURATION_MS:
                    # Step test only: the full time has passed, so the test succeeded
                    self.motor.disable()
                    if self.omega_out is not None:
                        self.omega_out.put(0)
                    self.done.put(DONE_SUCCEEDED)    # Tell taskuser the data is ready
                    self.state = S4_FINISHED  # Go to next state  
                   
                # If there's no more space AND time is maxed out
                elif not self.following and self.time_q.full():
                    # Step test only
                    self.motor.disable()
                    if self.omega_out is not None:
                        self.omega_out.put(0)
                    self.done.put(DONE_FAILED)    # Tell taskuser the test failed
                    self.state = S4_FINISHED    
                else:
                    # Normal control pass
                    if self.following:
                        self.sp = self.setpoint.get()    # Line task updates to current
                    self.encoder.update()    # Read the encoder and compute the change since last update
                    dt = self.encoder.dt / 1_000_000    # Convert time from s to ms
                    omega = self.encoder.get_velocity() * self.counts_to_rad    # Save velocity in omega and convert counts to rad
                    # Copies measured wheel speed into Share is data is being shared
                    if self.omega_out is not None:    
                        self.omega_out.put(omega)
                    theta = self.encoder.get_position() * self.counts_to_rad    # Save position and convert from counts to rad
                   
                    # Controller returns a voltage, limited to +/- the supply voltage
                    volts = self.contr.update(self.sp, omega, self.kp_val,
                                              self.ki_val, dt, -self.V_SUPPLY, self.V_SUPPLY)
                    duty = self.motor_dir * volts_to_duty(volts, self.V_SUPPLY)    # Save duty cycle and convert from volts to duty cycle (signed)
                    self.motor.set_effort(duty)    # Send the newly calculated duty cycle to the motor
                    # If following is over record final data (signd and in proper units)
                    if not self.following:    
                        self.time_q.put(t_ms)    # Record time [ms]
                        self.pos_q.put(theta)    # Record position [rad]
                        self.vel_q.put(omega)    # Record velocity [rad/s]
                        self.volt_q.put(volts)    # Record voltage command [V]
            
            #S4_FINISHED
            elif self.state == S4_FINISHED:
                # If the user prints the data clear done flag for next run
                if not self.go.get():    
                    self.done.put(0)
                    self.state = S2_IDLE    # Go to next statefor another run
            
            # Unknown/Invalid state number
            else:
                raise ValueError('Invalid state')    # Stop and distpay error
 
            yield self.state    # Return control back to the scheduler