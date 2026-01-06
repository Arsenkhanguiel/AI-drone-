"""
Object Tracker with Kalman Filtering
=====================================
This module implements a Kalman filter-based object tracker that fuses
optical flow velocity measurements with position detection measurements.
"""

import numpy as np


class ObjectTracker:
    """
    A dual-source Kalman filter for tracking objects using both:
    1. Optical flow (velocity measurements)
    2. Object detection (position measurements)
    
    This fusion approach provides:
    - Smooth tracking even when detections are missed
    - Reduced noise in position estimates
    - Velocity estimation from position-only detections
    - Better handling of occlusions
    
    The state vector is: [x, y, vx, vy]
    - (x, y): Position in image coordinates (pixels)
    - (vx, vy): Velocity in pixels/frame
    
    Attributes:
        F (np.array): State transition matrix (4x4)
        Q (np.array): Process noise covariance (4x4)
        H_flow (np.array): Measurement matrix for optical flow (2x4)
        H_detect (np.array): Measurement matrix for detections (2x4)
        R_flow (np.array): Measurement noise covariance for optical flow (2x2)
        R_detect (np.array): Measurement noise covariance for detections (2x2)
        x_hat (np.array): Current state estimate (4x1)
        P (np.array): Error covariance matrix (4x4)
    """
    
    def __init__(self, dt, process_noise_variance, flow_measurement_variance,
                 detection_measurement_variance, initial_state=None, initial_covariance=None):
        """
        Initialize the object tracker with Kalman filter parameters.
        
        Args:
            dt (float): Time step between frames (typically 1/fps)
            process_noise_variance (float): Process noise variance (Q).
                                           Higher = more trust in measurements.
                                           Typical: 0.1-10
            flow_measurement_variance (float): Optical flow noise variance (R_flow).
                                              Optical flow is typically noisy.
                                              Typical: 10-100
            detection_measurement_variance (float): Detection noise variance (R_detect).
                                                   Detections are usually accurate.
                                                   Typical: 1-10
            initial_state (np.array, optional): Initial [x, y, vx, vy] estimate.
                                               Default: zeros
            initial_covariance (np.array, optional): Initial uncertainty (4x4).
                                                    Default: large uncertainty
        
        Example:
            >>> tracker = ObjectTracker(
            ...     dt=0.033,  # 30 fps
            ...     process_noise_variance=1.0,
            ...     flow_measurement_variance=50.0,
            ...     detection_measurement_variance=5.0
            ... )
        """
        # ====================================================================
        # State Transition Matrix (F) - Constant Velocity Model
        # ====================================================================
        # x[k+1] = x[k] + vx[k] * dt
        # y[k+1] = y[k] + vy[k] * dt
        # vx[k+1] = vx[k]  (constant velocity assumption)
        # vy[k+1] = vy[k]
        self.F = np.array([[1, 0, dt, 0],   # x_new = x + vx*dt
                           [0, 1, 0, dt],   # y_new = y + vy*dt
                           [0, 0, 1,  0],   # vx_new = vx
                           [0, 0, 0,  1]])  # vy_new = vy

        # ====================================================================
        # Process Noise Covariance (Q)
        # ====================================================================
        # Accounts for uncertainties in the motion model
        # (e.g., accelerations, jerky movements)
        self.Q = np.eye(4) * process_noise_variance

        # ====================================================================
        # Measurement Matrices
        # ====================================================================
        # H_flow: Optical flow measures velocity directly
        # z_flow = [vx, vy] = H_flow * [x, y, vx, vy]
        self.H_flow = np.array([[0, 0, 1, 0],  # Measure vx
                                [0, 0, 0, 1]]) # Measure vy
        
        # H_detect: Object detection measures position directly
        # z_detect = [x, y] = H_detect * [x, y, vx, vy]
        self.H_detect = np.array([[1, 0, 0, 0],  # Measure x
                                  [0, 1, 0, 0]]) # Measure y

        # ====================================================================
        # Measurement Noise Covariances
        # ====================================================================
        # R_flow: Optical flow is typically noisier
        self.R_flow = np.eye(2) * flow_measurement_variance
        
        # R_detect: Object detection is typically more accurate
        self.R_detect = np.eye(2) * detection_measurement_variance

        # ====================================================================
        # Initial State Estimate
        # ====================================================================
        if initial_state is not None:
            self.x_hat = initial_state.reshape((4, 1))
        else:
            # Start with zero position and velocity
            self.x_hat = np.zeros((4, 1))

        # ====================================================================
        # Initial Error Covariance
        # ====================================================================
        if initial_covariance is not None:
            self.P = initial_covariance
        else:
            # Large initial uncertainty (we don't know where the object is)
            self.P = np.eye(4) * 1000

    def predict(self):
        """
        Perform the prediction step of the Kalman filter.
        
        This step uses the motion model to predict the next state
        based on the current estimate. Called once per frame before
        any measurements are incorporated.
        
        Prediction equations:
        - x_hat[k|k-1] = F * x_hat[k-1|k-1]
        - P[k|k-1] = F * P[k-1|k-1] * F^T + Q
        
        Note:
            This increases uncertainty (P grows) since we're predicting
            without measurements.
        """
        # Predict next state using motion model
        self.x_hat = self.F @ self.x_hat
        
        # Predict next covariance (uncertainty increases)
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update_flow(self, flow_vx, flow_vy):
        """
        Update the state estimate with an optical flow measurement.
        
        Optical flow provides velocity measurements (vx, vy) which help
        maintain smooth tracking between detection frames.
        
        Args:
            flow_vx (float): Optical flow velocity in x direction (pixels/frame)
            flow_vy (float): Optical flow velocity in y direction (pixels/frame)
            
        The update uses the Kalman gain to balance:
        - The prediction (based on the motion model)
        - The measurement (optical flow data)
        
        Higher R_flow (more noise) → less trust in flow, more in prediction
        Lower R_flow (less noise) → more trust in flow, less in prediction
        """
        # Measurement vector
        z_flow = np.array([[flow_vx],
                           [flow_vy]])
        
        # Innovation (measurement residual)
        # y = z - H*x_hat (difference between measurement and prediction)
        y_flow = z_flow - self.H_flow @ self.x_hat
        
        # Innovation covariance
        # S = H*P*H^T + R
        S_flow = self.H_flow @ self.P @ self.H_flow.T + self.R_flow
        
        # Kalman gain (optimal blending factor)
        # K = P*H^T*S^-1
        K_flow = self.P @ self.H_flow.T @ np.linalg.inv(S_flow)
        
        # Update state estimate
        # x_hat = x_hat + K*y (blend prediction with measurement)
        self.x_hat = self.x_hat + K_flow @ y_flow
        
        # Update error covariance
        # P = (I - K*H)*P (uncertainty decreases after measurement)
        self.P = (np.eye(4) - K_flow @ self.H_flow) @ self.P

    def update_detection(self, detect_x, detect_y):
        """
        Update the state estimate with an object detection measurement.
        
        Object detection provides position measurements (x, y) which are
        typically more accurate than optical flow but may be intermittent.
        
        Args:
            detect_x (float): Detected x position (pixels)
            detect_y (float): Detected y position (pixels)
            
        The velocity is not directly measured but is estimated by the
        Kalman filter based on how the position changes over time.
        """
        # Measurement vector
        z_detect = np.array([[detect_x],
                             [detect_y]])
        
        # Innovation (measurement residual)
        y_detect = z_detect - self.H_detect @ self.x_hat
        
        # Innovation covariance
        S_detect = self.H_detect @ self.P @ self.H_detect.T + self.R_detect
        
        # Kalman gain
        K_detect = self.P @ self.H_detect.T @ np.linalg.inv(S_detect)
        
        # Update state estimate
        self.x_hat = self.x_hat + K_detect @ y_detect
        
        # Update error covariance (uncertainty decreases)
        self.P = (np.eye(4) - K_detect @ self.H_detect) @ self.P

    def get_state(self):
        """
        Get the current state estimate.
        
        Returns:
            tuple: A tuple containing:
                - position (tuple): Estimated (x, y) position in pixels
                - velocity (tuple): Estimated (vx, vy) velocity in pixels/frame
        
        Example:
            >>> pos, vel = tracker.get_state()
            >>> print(f"Position: {pos}, Velocity: {vel}")
            Position: (120.5, 200.3), Velocity: (5.2, -3.1)
        """
        position = (self.x_hat[0, 0], self.x_hat[1, 0])
        velocity = (self.x_hat[2, 0], self.x_hat[3, 0])
        return position, velocity


# ============================================================================
# USAGE EXAMPLE
# ============================================================================
# tracker = ObjectTracker(dt=0.033, process_noise_variance=1.0,
#                         flow_measurement_variance=50.0,
#                         detection_measurement_variance=5.0)
#
# # Each frame:
# tracker.predict()  # Predict next state
#
# # If we have optical flow:
# tracker.update_flow(vx, vy)
#
# # If we have a detection:
# tracker.update_detection(x, y)
#
# # Get current estimate:
# pos, vel = tracker.get_state()
