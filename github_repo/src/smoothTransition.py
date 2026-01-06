"""
Smooth Transition Calculator
=============================
This module provides smooth interpolation for transitioning values over time.
Useful for predicting positions between sensor updates.
"""

import time


class SmoothTransition:
    """
    A class that smoothly interpolates values between updates.
    
    This is particularly useful for:
    - Predicting object positions between detection frames
    - Smoothing sensor readings that update at irregular intervals
    - Reducing jitter in control loops
    
    The class calculates the rate of change between updates and uses it
    to predict intermediate values.
    
    Attributes:
        current_value (float): The most recent value
        previous_value (float): The value before the current one
        previous_time (float): Timestamp of the previous update
        current_time (float): Timestamp of the current update
        duration (float): Time elapsed between previous and current update
        delta_value (float): Change in value (not currently used)
        change_speed (float): Rate of change (units per second)
    """
    
    def __init__(self, initial_value=0.0):
        """
        Initialize the smooth transition calculator.
        
        Args:
            initial_value (float): Starting value for the transition
        """
        self.current_value = initial_value
        self.previous_value = initial_value
        self.previous_time = time.time()
        self.current_time = self.previous_time
        self.duration = 1.0  # Default duration of transition (seconds)
        self.delta_value = 0
        self.change_speed = 0  # Rate of change (units/second)

    def update_value(self, new_value):
        """
        Update with a new measurement and calculate the rate of change.
        
        This method:
        1. Stores the current value as the previous value
        2. Sets the new value as the current value
        3. Calculates how fast the value is changing
        
        The change_speed is multiplied by 0.9 to provide slight damping
        and prevent over-prediction.
        
        Args:
            new_value (float): The new measured value
        """
        # Shift current to previous
        self.previous_value = self.current_value
        self.previous_time = self.current_time
        
        # Update current values
        self.current_value = new_value
        self.current_time = time.time()
        
        # Calculate time elapsed since last update
        self.duration = self.current_time - self.previous_time
        
        # Calculate rate of change
        if self.previous_value is None or self.current_value is None:
            # No valid rate of change if either value is None
            self.change_speed = 0
        else:
            # Rate of change with 0.9 damping factor
            self.change_speed = 0.9 * (self.current_value - self.previous_value) / self.duration

    def get_value(self):
        """
        Get the interpolated value at the current time.
        
        This method predicts what the value should be right now based on:
        - The last measured value
        - The calculated rate of change
        - Time elapsed since the last update
        
        This is useful for maintaining smooth control between sensor updates.
        
        Returns:
            float: The predicted/interpolated current value
            
        Example:
            If an object was detected at position 10.0 at t=0.0s,
            and at position 15.0 at t=1.0s, then:
            - change_speed = 0.9 * (15.0 - 10.0) / 1.0 = 4.5 units/sec
            - At t=1.5s, get_value() returns: 15.0 + 4.5 * 0.5 = 17.25
        """
        # Calculate time elapsed since the last measurement
        elapsed_time = time.time() - self.current_time
        
        # Calculate predicted change based on rate and elapsed time
        delta = self.change_speed * elapsed_time
        
        # Handle None values gracefully
        if self.current_value is None:
            simulated_value = 0
        else:
            # Predict current value by extrapolating from last measurement
            simulated_value = self.current_value + delta
        
        return simulated_value
