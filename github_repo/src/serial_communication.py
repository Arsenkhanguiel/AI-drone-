"""
Serial Communication with Flight Controller
============================================
This module handles serial communication between the Raspberry Pi and the
flight controller (e.g., Arduino/STM32) for sending commands and receiving data.
"""

import serial
from enum import Enum
import time
import threading
from log import logger
from serial_ports import serial_ports


class FlightModes(Enum):
    """Flight modes for the drone."""
    ALT = 2   # Altitude hold mode
    LAND = 4  # Landing mode


class StartModes(Enum):
    """Arming states for the drone."""
    ARMED = 2      # Motors armed and ready
    DISARMED = 0   # Motors disarmed (safe)


def init_serial(baud):
    """
    Automatically detect and open a serial port for the flight controller.
    
    This function:
    1. Gets a list of all available serial ports
    2. Filters out COM1 (Windows reserved port)
    3. If only one port remains, uses that
    4. Otherwise, prefers ports with "USB" in the name
    
    Args:
        baud (int): Baud rate for serial communication (e.g., 250000)
        
    Returns:
        serial.Serial: Opened serial port object, or None if no port found
        
    Example:
        >>> ser = init_serial(250000)
        >>> if ser:
        >>>     print(f"Connected to {ser.port}")
    """
    ser = None
    ser_p = serial_ports()
    
    # Remove COM1 (Windows system port) from candidates
    if 'COM1' in ser_p:
        ser_p.pop(ser_p.index('COM1'))
    
    if len(ser_p) == 1:
        # Only one port available, use it
        ser = serial.Serial(ser_p[0], baud, timeout=1)
    else:
        # Multiple ports: prefer USB ports
        for p in ser_p:
            if "USB" in p:
                ser = serial.Serial(p, baud, timeout=1)
                break
                
    return ser


class Communicator:
    """
    Handles serial communication with the flight controller.
    
    This class provides methods to:
    - Send commands to the flight controller
    - Read telemetry data
    - Manage the serial port connection
    
    Attributes:
        ser (serial.Serial): The serial port object
    """
    
    def __init__(self, baud, com=None):
        """
        Initialize the serial communicator.
        
        Args:
            baud (int): Baud rate (e.g., 250000)
            com (str, optional): Specific COM port to use (e.g., 'COM3', '/dev/ttyUSB0').
                                If None, auto-detects the port.
        """
        if com:
            # Use specified port
            self.ser = serial.Serial(com, baud, timeout=1)
        else:
            # Auto-detect port
            self.ser = init_serial(baud)
            logger.debug(f'Serial port: {self.ser}')

    def serial_w(self, msg):
        """
        Write a command message to the flight controller.
        
        Messages are sent as UTF-8 encoded strings with a newline terminator.
        All messages are logged for debugging.
        
        Args:
            msg (str): Command string to send (e.g., "ctrl|1|0|50|0|0")
        """
        self.ser.write(bytes(msg + "\n", 'utf-8'))
        logger.info(f'Serial msg: {msg}')

    def serial_readline(self):
        """
        Read one line of data from the flight controller.
        
        Returns:
            bytes: A line of data if available, None otherwise
            
        Example:
            >>> line = com.serial_readline()
            >>> if line:
            >>>     print(line.decode('utf-8'))
        """
        line = self.ser.readline()
        if line:
            return line

    def close_port(self):
        """Close the serial port connection."""
        self.ser.close()
        logger.debug('Serial port closed')

    def open_port(self):
        """Open the serial port connection."""
        self.ser.open()
        logger.debug('Serial port opened')

    def refresh_port(self):
        """
        Refresh the serial connection by closing and reopening.
        
        Useful for recovering from communication errors.
        """
        self.close_port()
        self.open_port()


# ============================================================================
# PID Configuration Commands
# ============================================================================
# These functions generate command strings for updating PID parameters
# on the flight controller. PID values are multiplied by 100 to send
# as integers (e.g., 0.7 -> 70)

def r_pid(p, i, d):
    """Generate roll PID update command."""
    return f"r_pid|{int(p * 100)}|{int(i * 100)}|{int(d * 100)}"


def p_pid(p, i, d):
    """Generate pitch PID update command."""
    return f"p_pid|{int(p * 100)}|{int(i * 100)}|{int(d * 100)}"


def alt_pid(p, i, d):
    """Generate altitude PID update command."""
    return f"alt_pid|{int(p * 100)}|{int(i * 100)}|{int(d * 100)}"


def yaw_pid(p, i, d):
    """Generate yaw PID update command."""
    return f"yaw_pid|{int(p * 100)}|{int(i * 100)}|{int(d * 100)}"


# ============================================================================
# Control Commands
# ============================================================================

def ctrl(s: int = -1, roll: int = 0, pitch: int = 0, throttle: int = 0, yaw: int = 0):
    """
    Generate a control command for the flight controller.
    
    This is the main command for controlling the drone's movement.
    
    Args:
        s (int): State/mode flag (-1 for normal operation)
        roll (int): Roll command in PWM units (-500 to 500)
                   Negative = roll left, Positive = roll right
        pitch (int): Pitch command in PWM units (-500 to 500)
                    Negative = pitch forward, Positive = pitch backward
        throttle (int): Throttle command (altitude adjustment)
        yaw (int): Yaw command in PWM units (-500 to 500)
                  Negative = turn left, Positive = turn right
    
    Returns:
        str: Command string in format "ctrl|s|roll|pitch|throttle|yaw"
        None: If input values exceed safe limits
        
    Example:
        >>> cmd = ctrl(s=1, roll=0, pitch=50, throttle=1500, yaw=0)
        >>> # Move forward with pitch=50, maintain throttle at 1500
    """
    # Validate roll and pitch limits
    for val in [roll, pitch]:
        if abs(val) > 500:
            logger.error(f'Invalid angle value: {val}')
            return None
    
    # Validate yaw limits
    for val in [yaw]:
        if abs(val) > 500:
            logger.error(f'Invalid channel value: {val}')
            return None
    
    return f"ctrl|{s}|{int(roll)}|{int(pitch)}|{int(throttle)}|{int(yaw)}"


def manual_takeoff(takeoff):
    """
    Generate a manual throttle command.
    
    Args:
        takeoff (int): Throttle value (typically 1000-2000)
        
    Returns:
        str: Throttle command string
    """
    return f"throttle|{takeoff}"


def flight_mode(mode: int):
    """
    Generate a flight mode change command.
    
    Args:
        mode (int): Flight mode value (use FlightModes enum)
        
    Returns:
        str: Flight mode command string
    """
    return f'flight_mode|{mode}'


def alt_setpoint(setpoint: int):
    """
    Generate an altitude setpoint command.
    
    Args:
        setpoint (int): Target altitude in centimeters
        
    Returns:
        str: Altitude setpoint command string
    """
    return f'alt_sp|{setpoint}'
