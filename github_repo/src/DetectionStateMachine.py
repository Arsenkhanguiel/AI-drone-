"""
Detection State Machine
========================
This module implements a state machine for robust object detection tracking.
It filters out false positives and maintains consistent object tracking.
"""

import numpy as np


class DetectionStateMachine:
    """
    A state machine for reliable object detection with confirmation and loss handling.
    
    The state machine helps ensure that:
    - Random false detections don't trigger control actions
    - Temporary occlusions don't immediately lose tracking
    - Objects are consistently tracked with the same ID
    - Sudden large movements are detected as potentially different objects
    
    States:
    - 'Not Detected': No object currently being tracked
    - 'Tentatively Detected': Object seen but not yet confirmed
    - 'Confirmed Detected': Object consistently detected and tracked
    - 'Far Detected': Object detected but far from expected position (likely different object)
    - 'Lost': Object was being tracked but has been lost
    
    Attributes:
        state (str): Current state of the state machine
        confirm_counter (int): Number of consecutive frames with detections
        missed_counter (int): Number of consecutive frames without detections
        without_detection_counter (int): Total frames without detection since last confirm
        previous_bbox (list): Previous bounding box [x_center, y_center, width, height]
        previous_track_id (int): ID of the currently tracked object
        min_confirm_frames (int): Frames needed to confirm detection
        max_missed_frames (int): Frames before losing tracking
        position_threshold (float): Maximum allowed movement between frames (pixels)
        size_threshold (float): Maximum allowed size change ratio
    """
    
    def __init__(self, min_confirm_frames=4, max_missed_frames=4, 
                 position_threshold=70, size_threshold=0.4):
        """
        Initialize the detection state machine.
        
        Args:
            min_confirm_frames (int): Number of consecutive detections needed
                                     to confirm an object (default: 4)
            max_missed_frames (int): Number of consecutive misses before
                                    losing track (default: 4)
            position_threshold (float): Maximum pixel movement allowed between
                                       frames (default: 70). Larger movements
                                       are flagged as potentially different objects.
            size_threshold (float): Maximum relative size change allowed
                                   (default: 0.4 = 40%). Larger changes suggest
                                   a different object or detection error.
        """
        self.state = 'Not Detected'
        self.confirm_counter = 0
        self.missed_counter = 0
        self.without_detection_counter = 1000  # Start high to indicate no detection
        
        # Tracking information
        self.previous_bbox = None  # Format: [x_center, y_center, width, height]
        self.previous_track_id = None
        
        # Thresholds
        self.min_confirm_frames = min_confirm_frames
        self.max_missed_frames = max_missed_frames
        self.position_threshold = position_threshold
        self.size_threshold = size_threshold

    def reset(self):
        """
        Reset the state machine to initial state.
        
        Called when an object is lost or when starting fresh.
        """
        self.state = 'Not Detected'
        self.confirm_counter = 0
        self.missed_counter = 0
        self.previous_bbox = None
        self.previous_track_id = None

    def update(self, detection, track_id):
        """
        Update the state machine with a new detection (or None if no detection).
        
        This is the main method called each frame with detection results.
        It implements the state machine logic and updates the internal state.
        
        Args:
            detection (list or None): Bounding box [x_center, y_center, width, height]
                                     or None if no detection
            track_id (int or None): Unique ID of the detected object, or None
        
        State Transitions:
        - Not Detected → Tentatively Detected: First detection seen
        - Tentatively Detected → Confirmed Detected: After min_confirm_frames
        - Confirmed Detected → Lost: After max_missed_frames without detection
        - Any state → Far Detected: Detection too far from previous position
        - Far Detected/Lost → Not Detected: Reset after complete loss
        """
        if detection is not None:
            # We have a detection this frame
            
            if self.previous_track_id is not None:
                # We were already tracking something
                if track_id == self.previous_track_id:
                    # Same object ID as before - check spatial consistency
                    if self.previous_bbox is not None:
                        if not self.is_spatially_consistent(self.previous_bbox, detection):
                            # Object moved too far or changed size too much
                            # Likely a different object or detection error
                            self.state = 'Far Detected'
                            detection = None  # Ignore this detection
                else:
                    # Different object ID - ignore it
                    # We only track one object at a time
                    detection = None
            else:
                # No previous track, start tracking this one
                self.previous_track_id = track_id

            if detection is not None:
                # Valid detection that passes all checks
                self.missed_counter = 0  # Reset missed counter
                
                if self.state == 'Not Detected' or self.state == 'Far Detected':
                    # Start tentative tracking
                    self.state = 'Tentatively Detected'
                    self.confirm_counter = 1
                    
                elif self.state == 'Tentatively Detected':
                    # Build up confirmation
                    self.confirm_counter += 1
                    if self.confirm_counter >= self.min_confirm_frames:
                        # Enough consecutive detections - confirm!
                        self.state = 'Confirmed Detected'
                        self.without_detection_counter = 0
                
                else:
                    # Already confirmed, stay confirmed
                    self.state = 'Confirmed Detected'
                    self.without_detection_counter = 0

                # Save this detection for next frame's spatial consistency check
                self.previous_bbox = detection
                self.previous_track_id = track_id
                
            else:
                # Detection was rejected (spatial inconsistency or wrong ID)
                self.missed_counter += 1
                self.without_detection_counter += 1
                
                if self.missed_counter >= self.max_missed_frames:
                    # Too many misses - lost the object
                    self.state = 'Lost'
                    self.reset()
                    
        else:
            # No detection this frame
            self.missed_counter += 1
            self.without_detection_counter += 1
            
            if self.missed_counter >= self.max_missed_frames:
                # Lost tracking after too many misses
                self.state = 'Lost'
                self.reset()

    def is_spatially_consistent(self, prev_bbox, curr_bbox):
        """
        Check if a detection is spatially consistent with the previous one.
        
        A detection is consistent if:
        1. It hasn't moved too far (< position_threshold pixels)
        2. Its size hasn't changed too much (< size_threshold ratio)
        
        Args:
            prev_bbox (list): Previous bounding box [x_center, y_center, width, height]
            curr_bbox (list): Current bounding box [x_center, y_center, width, height]
            
        Returns:
            bool: True if consistent, False otherwise
            
        Example:
            >>> prev = [100, 100, 50, 50]  # x=100, y=100, w=50, h=50
            >>> curr = [110, 105, 52, 48]  # Moved 11 pixels, slight size change
            >>> is_spatially_consistent(prev, curr)
            True  # Within thresholds
            
            >>> curr = [200, 200, 50, 50]  # Moved 141 pixels
            >>> is_spatially_consistent(prev, curr)
            False  # Too far!
        """
        # Extract centers (x, y)
        prev_center = prev_bbox[:2]
        curr_center = curr_bbox[:2]
        
        # Calculate Euclidean distance between centers
        movement = np.linalg.norm(np.array(curr_center) - np.array(prev_center))
        
        # Calculate areas
        prev_area = prev_bbox[2] * prev_bbox[3]  # width * height
        curr_area = curr_bbox[2] * curr_bbox[3]
        
        # Calculate relative size change
        if prev_area > 0:
            size_change = abs(curr_area - prev_area) / prev_area
        else:
            size_change = 0
        
        # Check both conditions
        position_ok = movement <= self.position_threshold
        size_ok = size_change <= self.size_threshold
        
        return position_ok and size_ok
