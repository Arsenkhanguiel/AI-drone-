"""
Low-Pass Filter Implementation
==============================
This module implements a simple low-pass filter for smoothing noisy sensor data.
A low-pass filter reduces high-frequency noise while preserving the underlying signal trend.
"""


class lowPassFilter:
    """
    A low-pass filter that smooths measurement data by reducing high-frequency noise.
    
    The filter uses a weighted combination of:
    - Previous filtered value
    - Previous measurement
    - Current measurement
    
    This helps stabilize sensor readings and reduce jitter in control systems.
    
    Attributes:
        last_meas (float): The previous measurement value
        last_filtered (float): The previous filtered output value
        a (float): Weight coefficient for the previous filtered value
        b (float): Weight coefficient for measurements
    """
    
    def __init__(self, a, b):
        """
        Initialize the low-pass filter.
        
        Args:
            a (float): Coefficient for the previous filtered value (typically 0 < a < 1)
            b (float): Coefficient for measurements (typically small, e.g., 0.1-0.3)
                      Higher b means faster response but less filtering
        
        Note:
            The coefficients should satisfy: a + 2*b = 1 for proper normalization
        """
        self.last_meas = 0
        self.last_filtered = 0
        self.a = a
        self.b = b

    def update(self, measurement):
        """
        Process a new measurement through the filter.
        
        The filter equation is:
        y[n] = a*y[n-1] + b*x[n-1] + b*x[n]
        
        where:
        - y[n] is the new filtered value
        - y[n-1] is the previous filtered value
        - x[n] is the current measurement
        - x[n-1] is the previous measurement
        
        Args:
            measurement (float): The new measurement value to filter
            
        Returns:
            float: The filtered value
        """
        new_filtered = self.a * self.last_filtered + self.b * self.last_meas + self.b * measurement
        
        # Update state for next iteration
        self.last_filtered = new_filtered
        self.last_meas = measurement
        
        return new_filtered
