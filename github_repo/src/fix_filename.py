"""
Log File Management
===================
This module handles automatic renaming and rotation of log files to prevent
overwriting existing logs when the program restarts.
"""

import os


def get_next_filename(filename, ext, directory=''):
    """
    Generate the next available numbered filename in a directory.
    
    This function finds the next available filename by appending an incrementing
    number to the base filename. For example, if 'debug.log' exists, it returns
    'debug1.log'. If that also exists, it tries 'debug2.log', and so on.
    
    Args:
        filename (str): Base filename without extension (e.g., 'debug')
        ext (str): File extension including the dot (e.g., '.log')
        directory (str): Directory path where the file should be checked.
                        If empty, uses current directory.
    
    Returns:
        str: The next available filename with number suffix (e.g., 'debug1.log')
    
    Example:
        >>> get_next_filename('debug', '.log', 'logs/')
        'debug1.log'  # If logs/debug.log exists
        'debug2.log'  # If logs/debug1.log also exists
    """
    ctr = 0
    while True:
        ctr += 1
        # Construct the full path with number suffix
        candidate = directory + filename + str(ctr) + ext
        
        # Return the first filename that doesn't exist
        if not os.path.exists(candidate):
            return filename + str(ctr) + ext


def refresh_log_names():
    """
    Rename all existing log files to numbered versions.
    
    This function is typically called at program startup to preserve logs from
    previous runs. It renames files like 'debug.log' to 'debug1.log', 'debug2.log', etc.
    
    The following log files are rotated:
    - critical.log: Critical errors
    - debug.log: Debug information
    - error.log: Error messages
    - info.log: Informational messages
    - warning.log: Warning messages
    - movement.log: Movement/telemetry data
    
    All log files are expected to be in the 'logs/' subdirectory.
    
    Example:
        Before:
            logs/debug.log (current)
            logs/debug1.log (previous run)
            
        After calling refresh_log_names():
            logs/debug2.log (renamed from debug.log)
            logs/debug1.log (unchanged)
    """
    subdirectory = 'logs/'
    ext = '.log'
    
    # List of log files to rotate
    log_files = ['critical', 'debug', 'error', 'info', 'warning', 'movement']
    
    for filename in log_files:
        # Get the next available numbered filename
        new_filename = get_next_filename(filename, ext, subdirectory)
        
        # Construct full paths
        old_path = subdirectory + filename + ext
        new_path = subdirectory + new_filename
        
        # Rename the file if it exists
        if os.path.exists(old_path):
            os.rename(old_path, new_path)
            print(f"Renamed: {old_path} -> {new_path}")
