"""
Kalman Filter for Position and Velocity Tracking
=================================================
This module implements a Kalman filter using OpenCV for tracking object
positions and velocities with noise reduction.
"""

import cv2
import numpy as np


class KalmanFilter:
    """
    A Kalman filter for 2D position and velocity estimation.
    
    The Kalman filter is an optimal estimator that:
    - Combines noisy measurements with predictions
    - Estimates both position (x, y) and velocity (vx, vy)
    - Reduces measurement noise
    - Provides smooth, consistent tracking
    
    State vector: [x, y, vx, vy]
    - x, y: Position coordinates
    - vx, vy: Velocity in x and y directions
    
    Measurement vector: [x, y]
    - We measure position directly but estimate velocity
    
    Attributes:
        kalman_filter (cv2.KalmanFilter): OpenCV Kalman filter instance
        inited (bool): Whether the filter has been initialized with a measurement
    """
    
    def __init__(self, R=None, Q=None):
        """
        Initialize the Kalman filter with system matrices and noise parameters.
        
        Args:
            R (np.array, optional): Measurement noise covariance matrix (2x2).
                                   Default: [[0.1, 0], [0, 0.1]]
                                   Higher values = less trust in measurements
            Q (np.array, optional): Process noise covariance matrix (4x4).
                                   Default: 0.8 * I (identity)
                                   Higher values = more trust in measurements
        
        The filter uses a constant velocity motion model:
        - Position changes based on velocity
        - Velocity is assumed constant (plus process noise)
        """
        # ====================================================================
        # State Transition Matrix (F)
        # ====================================================================
        # Describes how state evolves: x[k] = F * x[k-1]
        # For constant velocity model:
        #   x[k] = x[k-1] + vx[k-1] * dt
        #   y[k] = y[k-1] + vy[k-1] * dt
        #   vx[k] = vx[k-1]
        #   vy[k] = vy[k-1]
        # Assuming dt = 1 (one time step)
        F = np.array([[1, 0, 1, 0],  # x  = x  + vx
                      [0, 1, 0, 1],  # y  = y  + vy
                      [0, 0, 1, 0],  # vx = vx
                      [0, 0, 0, 1]], # vy = vy
                     dtype=np.float32)

        # ====================================================================
        # Measurement Matrix (H)
        # ====================================================================
        # Describes which states we can measure: z[k] = H * x[k]
        # We only measure position [x, y], not velocity
        H = np.array([[1, 0, 0, 0],  # Measure x
                      [0, 1, 0, 0]], # Measure y
                     dtype=np.float32)

        # ====================================================================
        # Measurement Noise Covariance (R)
        # ====================================================================
        # Represents uncertainty in measurements
        # Diagonal matrix: noise in x and y are independent
        if R is None:
            R = np.array([[0.1, 0],    # Small noise in x measurements
                          [0, 0.1]],   # Small noise in y measurements
                         dtype=np.float32)

        # ====================================================================
        # Process Noise Covariance (Q)
        # ====================================================================
        # Represents uncertainty in the motion model
        # Accounts for acceleration and unexpected changes
        if Q is None:
            Q = np.array([[0.8, 0, 0, 0],    # Position x variance
                          [0, 0.8, 0, 0],    # Position y variance
                          [0, 0, 0.8, 0],    # Velocity x variance
                          [0, 0, 0, 0.8]],   # Velocity y variance
                         dtype=np.float32)

        # Create OpenCV Kalman filter
        # Parameters: state dimensions (4), measurement dimensions (2)
        self.kalman_filter = cv2.KalmanFilter(4, 2)
        self.kalman_filter.transitionMatrix = F
        self.kalman_filter.measurementMatrix = H
        self.kalman_filter.measurementNoiseCov = R
        self.kalman_filter.processNoiseCov = Q
        
        self.inited = False  # Not initialized until first measurement

    def set_init_state(self, x, y):
        """
        Initialize the filter with the first measurement.
        
        This should be called with the first detected position before
        using predict() or correct().
        
        Args:
            x (float): Initial x position
            y (float): Initial y position
            
        Note:
            Initial velocity is set to zero [0, 0]
        """
        # Initialize state: [x, y, vx=0, vy=0]
        initial_state = np.array([x, y, 0, 0], dtype=np.float32)
        self.kalman_filter.statePre = initial_state
        
        # Correct with the first measurement to initialize covariance
        measured = np.array([[np.float32(x)], [np.float32(y)]])
        self.kalman_filter.correct(measured)
        
        self.inited = True

    def predict(self, x, y):
        """
        Update the filter with a new measurement and predict the next state.
        
        This method:
        1. Corrects the current state with the measurement
        2. Predicts the next state based on the motion model
        
        Args:
            x (float): Measured x position
            y (float): Measured y position
            
        Returns:
            tuple: Predicted (x, y) position for the next time step
            
        Note:
            Despite the name "predict", this actually does a correction step
            followed by prediction. Use correct() if you want the corrected
            current state instead.
        """
        measured = np.array([[np.float32(x)], [np.float32(y)]])
        self.kalman_filter.correct(measured)
        pred = self.kalman_filter.predict()
        return float(pred[0]), float(pred[1])

    def correct(self, x, y):
        """
        Update the filter with a measurement and return the corrected current state.
        
        This method:
        1. Predicts the next state based on previous estimate
        2. Corrects the prediction with the new measurement
        3. Returns the corrected current position
        
        Args:
            x (float): Measured x position
            y (float): Measured y position
            
        Returns:
            tuple: Corrected (x, y) position at the current time
            
        Use this when you want the best estimate of the current position
        (filtered/smoothed measurement), rather than a prediction of the
        next position.
        """
        measured = np.array([[np.float32(x)], [np.float32(y)]])
        self.kalman_filter.predict()
        cor = self.kalman_filter.correct(measured)
        return float(cor[0]), float(cor[1])
