"""
Serial Port Discovery
=====================
This module provides cross-platform detection of available serial ports.
Used to automatically find connected devices like flight controllers.
"""

import sys
import glob
import serial


def serial_ports():
    """
    Detect all available serial ports on the system.
    
    This function works across multiple platforms (Windows, Linux, macOS) and
    returns a list of serial port names that are currently available and accessible.
    
    Platform-specific port naming:
    - Windows: COM1, COM2, COM3, ..., COM256
    - Linux: /dev/ttyACM*, /dev/ttyUSB*, /dev/ttyS*, etc.
    - macOS: /dev/tty.*
    
    Returns:
        list: A list of available serial port names (e.g., ['COM3', 'COM5'] on Windows
              or ['/dev/ttyUSB0', '/dev/ttyACM0'] on Linux)
    
    Raises:
        EnvironmentError: If the platform is not supported
    
    Example:
        >>> ports = serial_ports()
        >>> print(ports)
        ['/dev/ttyUSB0', '/dev/ttyACM0']
    """
    # Determine potential port names based on platform
    if sys.platform.startswith('win'):
        # Windows: Check COM1 through COM256
        ports = ['COM%s' % (i + 1) for i in range(256)]
        
    elif sys.platform.startswith('linux') or sys.platform.startswith('cygwin'):
        # Linux/Cygwin: Look for tty devices
        # This excludes the current terminal "/dev/tty"
        ports = glob.glob('/dev/tty[A-Za-z]*')
        
    elif sys.platform.startswith('darwin'):
        # macOS: Look for all tty devices
        ports = glob.glob('/dev/tty.*')
        
    else:
        raise EnvironmentError('Unsupported platform')

    # Test each potential port to see if it's accessible
    result = []
    for port in ports:
        try:
            # Try to open and immediately close the port
            s = serial.Serial(port)
            s.close()
            # If successful, add to results
            result.append(port)
        except (OSError, serial.SerialException):
            # Port doesn't exist or is inaccessible, skip it
            pass
            
    return result
