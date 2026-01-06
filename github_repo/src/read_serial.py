"""
Serial Monitor Utility
======================
This script reads and displays data from the flight controller in real-time.
Useful for debugging and monitoring telemetry during development.
"""

import os
import serial
from serial_communication import Communicator
from serial_ports import serial_ports

# Initialize serial communication at 250000 baud
com = Communicator(250000)

# Counter for managing screen refresh
ctr = 0

try:
    print("=== Serial Monitor Started ===")
    print("Press Ctrl+C to exit\n")
    
    while True:
        # Read one line from the flight controller
        line = com.serial_readline()
        
        if line:
            ctr += 1
            
            # Display the first 12 lines after each refresh
            if ctr < 13:
                try:
                    # Decode and print the line
                    decoded = line.decode('utf-8').strip()
                    print(f"{ctr:2d}: {decoded}")
                except UnicodeDecodeError:
                    # Handle non-UTF8 data
                    print(f"{ctr:2d}: [Binary data: {line.hex()}]")
            
            # Clear screen and reset counter after 36 lines
            if ctr == 36:
                os.system('cls' if os.name == 'nt' else 'clear')
                print("=== Serial Monitor (Refreshed) ===\n")
                ctr = 0
                
except KeyboardInterrupt:
    print("\n\n=== Serial Monitor Stopped ===")
    com.close_port()
    print("Serial port closed safely")

# ============================================================================
# USAGE
# ============================================================================
# Run this script while the flight controller is connected to:
# - Monitor sensor readings (gyro, accelerometer, barometer, etc.)
# - View PID outputs and motor commands
# - Check for errors or warnings
# - Debug communication issues
#
# The screen refreshes every 36 lines to prevent scrolling off-screen.
# ============================================================================
