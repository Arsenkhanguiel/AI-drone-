#!/usr/bin/env python3
"""
Camera Test Script
==================
Test camera connectivity and display video feed.
"""

import sys
import cv2
sys.path.insert(0, '../src')


def test_camera(camera_index=0):
    """
    Test camera connection and display live feed.
    
    Args:
        camera_index (int): Camera device index (default: 0)
    """
    print(f"Testing camera {camera_index}...")
    
    # Open camera
    cap = cv2.VideoCapture(camera_index)
    
    if not cap.isOpened():
        print("❌ Error: Could not open camera")
        return False
    
    # Get camera properties
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    
    print(f"✅ Camera opened successfully")
    print(f"   Resolution: {width}x{height}")
    print(f"   FPS: {fps}")
    print("\nPress 'q' to quit\n")
    
    frame_count = 0
    
    while True:
        ret, frame = cap.read()
        
        if not ret:
            print("❌ Error: Could not read frame")
            break
        
        frame_count += 1
        
        # Add info overlay
        cv2.putText(frame, f"Frame: {frame_count}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(frame, "Press 'q' to quit", (10, height - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        # Display
        cv2.imshow('Camera Test', frame)
        
        # Check for quit
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    
    # Cleanup
    cap.release()
    cv2.destroyAllWindows()
    
    print(f"\n✅ Test complete. Captured {frame_count} frames.")
    return True


if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description='Test camera connectivity')
    parser.add_argument('--camera', type=int, default=0,
                        help='Camera index (default: 0)')
    args = parser.parse_args()
    
    test_camera(args.camera)
