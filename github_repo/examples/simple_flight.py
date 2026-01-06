#!/usr/bin/env python3
"""
Simple Flight Example
=====================
A minimal example showing how to use the autonomous landing system.
"""

import sys
import time
sys.path.insert(0, '../src')

from serial_communication import Communicator
from mission_control4 import MissionControl


def simple_flight():
    """
    Execute a simple autonomous flight sequence:
    1. Takeoff to 80cm
    2. Fly forward 50cm
    3. Activate object detection
    4. Track and land on target
    """
    print("=== Simple Autonomous Flight Example ===\n")
    
    # Initialize communication
    print("Connecting to flight controller...")
    com = Communicator(250000)
    
    # Create mission controller
    print("Initializing mission control...")
    mc = MissionControl(com)
    mc.initial_setup()
    mc.start_telemetry()
    
    # Initialize vision systems
    print("Starting camera and detection...")
    mc.init_camera_thread()
    mc.init_detection()
    mc.init_optical_stabilization()
    
    # Countdown to takeoff
    print("\nArming in:")
    for i in range(5, 0, -1):
        print(f"  {i}...")
        time.sleep(1)
    
    # Takeoff
    print("\n✈️  Taking off to 80cm...")
    mc.arm_and_takeoff(80)
    mc.start_optflow()
    time.sleep(2)
    
    # Navigate
    print("📍 Flying forward 50cm...")
    mc.fly_xy(50, 0)
    time.sleep(3)
    
    # Start tracking
    print("🎯 Starting object detection...")
    mc.start_detection()
    
    # Wait for stable detection
    print("⏳ Waiting for stable target lock...")
    while mc.stable_det_ctr < 10:
        time.sleep(0.1)
    print("✅ Target locked!")
    
    # Begin descent
    print("⬇️  Starting controlled descent...")
    mc.start_descent(-600)  # 600 cm/min
    
    # Hold position while descending
    print("🎯 Tracking target during descent...")
    print("   Press Ctrl+C to stop\n")
    
    try:
        while True:
            # Print status every second
            print(f"Altitude: {mc.current_altitude:.1f}cm | "
                  f"Position error: ({mc.pos_error_x:.1f}, {mc.pos_error_y:.1f})cm")
            time.sleep(1)
            
    except KeyboardInterrupt:
        print("\n\n⚠️  Flight interrupted by user")
    
    finally:
        # Safe shutdown
        print("\n🛑 Shutting down systems...")
        mc.stop_detection()
        mc.stop_optflow()
        mc.camera_thread.stop()
        mc.clear_control()
        mc.stop_telemetry()
        print("✅ Shutdown complete")


if __name__ == "__main__":
    try:
        simple_flight()
    except Exception as e:
        print(f"\n❌ Error: {e}")
        import traceback
        traceback.print_exc()
