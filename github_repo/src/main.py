"""
Main Flight Control Program
============================
This is the main entry point for the autonomous drone system.
It coordinates optical flow tracking, object detection, and flight control.
"""

import time
import traceback
from fix_filename import refresh_log_names
from load_conf import load_conf, save_conf

# Global mission control instance
mc = None


def setup():
    """
    Initialize all system components.
    
    This function:
    1. Refreshes log file names to preserve previous logs
    2. Initializes serial communication with the flight controller
    3. Creates the main MissionControl object
    
    Returns:
        MissionControl: Initialized mission control instance
    """
    # Rotate log files from previous runs
    refresh_log_names()

    # Initialize serial communication (250000 baud)
    from serial_communication import Communicator
    com = Communicator(250000)

    # Create mission control system
    from mission_control4 import MissionControl
    mc = MissionControl(com)
    
    return mc


def kill_threads(mc):
    """
    Gracefully shutdown all threads and systems.
    
    This function stops all running threads in the correct order:
    1. Stop object detection
    2. Stop optical flow processing
    3. Stop camera capture
    4. Clear control commands (return to safe state)
    5. Stop telemetry logging
    
    Args:
        mc (MissionControl): Mission control instance to shutdown
    """
    mc.stop_detection()
    mc.stop_optflow()
    mc.camera_thread.stop()
    mc.clear_control()
    mc.stop_telemetry()


def main():
    """
    Main program execution loop.
    
    This function orchestrates the entire flight sequence:
    1. System initialization
    2. Camera and detection setup
    3. Takeoff
    4. Navigation and object tracking
    5. Controlled descent
    6. Emergency handling
    """
    global mc
    
    # Load main configuration
    load_conf_main = load_conf("maindata.json")
    
    try:
        # ====================================================================
        # INITIALIZATION PHASE
        # ====================================================================
        print("=== Initializing System ===")
        mc = setup()
        mc.initial_setup()
        mc.start_telemetry()
        mc.clear_control()
        
        # ====================================================================
        # CAMERA AND DETECTION SETUP
        # ====================================================================
        print("=== Starting Camera and Detection ===")
        # Initialize camera thread for video capture
        mc.init_camera_thread()
        
        # Initialize object detection (must be done before optical flow)
        mc.init_detection()
        
        # Start video text overlay (for debugging/monitoring)
        mc.start_vid_text()
        
        # Initialize optical flow for position stabilization
        mc.init_optical_stabilization()
        
        # ====================================================================
        # ARMING AND TAKEOFF
        # ====================================================================
        print("=== Arming Sequence ===")
        print('Arming in:')
        for i in range(10):
            print(f"{10 - i} seconds")
            time.sleep(1)
        
        print('Arming and taking off...')
        # Arm motors and takeoff to 80cm altitude
        mc.arm_and_takeoff(80)
        
        # Start optical flow after takeoff
        mc.start_optflow()
        time.sleep(1.5)  # Allow optical flow to stabilize
        
        # ====================================================================
        # NAVIGATION COMMANDS
        # ====================================================================
        print("=== Beginning Navigation ===")
        # Fly in a pattern: left 50cm, then right 50cm
        mc.fly_xy(-50, 0)  # Fly left 50cm
        mc.fly_xy(50, 0)   # Fly right 50cm (return to center)
        
        # ====================================================================
        # START OBJECT DETECTION
        # ====================================================================
        print("=== Starting Object Detection ===")
        mc.start_detection()
        
        # Wait for stable detection (at least 10 consecutive confirmed detections)
        print("Waiting for stable detection...")
        while mc.stable_det_ctr < 10:
            time.sleep(0.1)
        
        print("=== STABLE DETECTION ACHIEVED ===")
        print()
        
        # ====================================================================
        # DESCENT PHASE
        # ====================================================================
        print("=== Starting Controlled Descent ===")
        # Start descending at -600 cm/min while maintaining position over target
        mc.start_descent(-600)
        
        # ====================================================================
        # HOLD POSITION
        # ====================================================================
        # Maintain position for 6000 seconds (100 minutes) or until interrupted
        # In practice, this will be interrupted by landing detection
        time.sleep(6000)
        
        # ====================================================================
        # SHUTDOWN
        # ====================================================================
        kill_threads(mc)
        
    except KeyboardInterrupt:
        # Handle Ctrl+C gracefully
        print("\n=== Emergency Stop - User Interrupted ===")
        traceback.print_exc()
        if mc:
            kill_threads(mc)
            
    except Exception as e:
        # Handle any other errors
        print("\n=== ERROR OCCURRED ===")
        traceback.print_exc()
        if mc:
            kill_threads(mc)


if __name__ == "__main__":
    main()


# ============================================================================
# NOTES ON FLIGHT SEQUENCE
# ============================================================================
# The flight sequence is designed for autonomous target tracking and landing:
#
# 1. INITIALIZATION: All sensors and systems are brought online
# 2. TAKEOFF: Drone lifts to safe altitude for optical flow to work
# 3. NAVIGATION: Pre-programmed movements to reach target area
# 4. DETECTION: Camera identifies and tracks the target object
# 5. STABILIZATION: Waits for confirmed stable detection
# 6. DESCENT: Slowly descends while maintaining position over target
# 7. LANDING: (Handled by flight controller once near ground)
#
# The commented-out code shows alternative flight patterns and configuration
# options that can be enabled by editing maindata.json
# ============================================================================
