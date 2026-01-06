"""
PID Parameter Update Utility
=============================
This standalone script allows manual updating of PID parameters on the
flight controller without running the full flight program.

Useful for tuning during ground tests.
"""

from serial_communication import Communicator, r_pid, p_pid, alt_pid, manual_takeoff, yaw_pid

# Initialize serial communication at 250000 baud
com = Communicator(250000)

# ============================================================================
# PID PARAMETER UPDATES
# ============================================================================
# Uncomment the parameter set you want to update and adjust values as needed

# Update Roll PID parameters
# com.serial_w(r_pid(0.7, 0.01, 8))   # P=0.7, I=0.01, D=8

# Update Pitch PID parameters
# com.serial_w(p_pid(0.8, 0.01, 8))   # P=0.8, I=0.01, D=8

# Update Altitude PID parameters
# com.serial_w(alt_pid(2.1, 0.2, 1.4))  # P=2.1, I=0.2, D=1.4

# Update Yaw PID parameters
com.serial_w(yaw_pid(5.0, 0.00, 0.8))  # P=5.0, I=0.0, D=0.8

# Send manual throttle command
# com.serial_w(manual_takeoff(1550))  # Throttle = 1550 PWM

# ============================================================================
# TUNING TIPS
# ============================================================================
# P (Proportional):
#   - Increases with error
#   - Too high: oscillation
#   - Too low: slow response
#
# I (Integral):
#   - Eliminates steady-state error
#   - Too high: oscillation and overshoot
#   - Too low: doesn't reach setpoint
#
# D (Derivative):
#   - Reduces overshoot
#   - Too high: noise amplification
#   - Too low: overshoot and oscillation
#
# Start with P only, then add D to reduce overshoot, finally add I if needed.
# ============================================================================
