"""
Configuration Management
========================
This module handles loading and saving configuration files for the flight control system.
Configuration includes PID parameters, LQR matrices, and various control settings.
"""

import json

# Default configuration with all control parameters
default_cfg = {
    # Control method selection
    "opt_control_method": "lqr",  # Method for optical flow control: "lqr" or "pid"
    "det_control_method": "lqr",  # Method for detection control: "lqr" or "pid"
    
    # ========================================================================
    # PID Parameters for Optical Flow Control
    # ========================================================================
    "opt_pos_pid": [0.3, 0, 0],      # Position PID [P, I, D] for optical flow
    "opt_speed_pid": [2, 0, 1],      # Velocity PID [P, I, D] for optical flow
    
    # ========================================================================
    # PID Parameters for Detection-based Control
    # ========================================================================
    "det_pos_pid": [0.3, 0, 0],      # Position PID [P, I, D] for detection
    "det_speed_pid": [2, 0, 1],      # Velocity PID [P, I, D] for detection
    
    # ========================================================================
    # Heading/Yaw Control
    # ========================================================================
    "heading_pid": [4, 0.1, 0],      # Heading PID [P, I, D]
    "yaw_pid_limit": 150,            # Maximum yaw control output (PWM units)
    
    # ========================================================================
    # Physical Parameters
    # ========================================================================
    "mass": 2.5,                     # Drone mass in kg
    
    # ========================================================================
    # LQR Parameters for Optical Flow Control
    # ========================================================================
    "Q_opt": [32.0, 12.0],           # State cost weights [position, velocity]
    "R_opt": 10,                     # Control effort cost weight
    
    # ========================================================================
    # LQR Parameters for Detection-based Control (altitude-dependent)
    # ========================================================================
    "Q_det": [35.0, 12.0],           # Default state cost weights
    "R_det": 7,                      # Default control effort cost weight
    
    # Altitude-specific LQR configurations
    # These override the default Q_det and R_det values at specific altitudes
    "det_configs": {
        "[0,30]": {                  # Low altitude (0-30cm)
            "Q_det": [65.0, 8.0],
            "R_det": 12
        },
        "[30,50]": {                 # Medium altitude (30-50cm)
            "Q_det": [65.0, 15.0],
            "R_det": 12
        },
        "[50,80]": {                 # High altitude (50-80cm)
            "Q_det": [70.0, 17.0],
            "R_det": 23
        }
    },
    
    # ========================================================================
    # Control Limits
    # ========================================================================
    "lqr_max_pwm": 400,              # Maximum PWM output from LQR controller
    "lqr_max_ctrl": 30,              # Maximum control signal (degrees or other units)
    
    # ========================================================================
    # Stability Parameters
    # ========================================================================
    "opt_stability_range": 1,        # Position error threshold for optical flow stability (cm)
    "det_stability_range": 1,        # Position error threshold for detection stability (cm)
    
    # ========================================================================
    # Takeoff Parameters
    # ========================================================================
    "takeoff_altitude": 10,          # Target takeoff altitude (cm)
    
    # ========================================================================
    # Altitude Compensation Coefficients
    # ========================================================================
    # These coefficients adjust control based on altitude to compensate for
    # changing camera field of view
    "altitude_coefficients": {
        "hor": 0.00228,              # Horizontal position scaling factor
        "vert": 0.00161              # Vertical position scaling factor
    },
    
    # ========================================================================
    # Integral Gains (Anti-windup control)
    # ========================================================================
    "ki_opt": 0.03,                  # Integral gain for optical flow control
    "ki_det": 0.1                    # Integral gain for detection control
}


def load_conf(conf_file):
    """
    Load configuration from a JSON file.
    
    Args:
        conf_file (str): Path to the configuration JSON file
        
    Returns:
        dict: Configuration dictionary containing all parameters
        
    Example:
        >>> config = load_conf('config.json')
        >>> print(config['mass'])
        2.5
    """
    with open(conf_file, 'r') as conf:
        config = json.loads(conf.read())
    return config


def save_conf(config, filename):
    """
    Save configuration to a JSON file.
    
    Args:
        config (dict): Configuration dictionary to save
        filename (str): Path where the configuration should be saved
        
    Example:
        >>> config = default_cfg.copy()
        >>> config['mass'] = 3.0
        >>> save_conf(config, 'new_config.json')
    """
    with open(filename, 'w') as conf:
        conf.write(json.dumps(config, indent=4))


# Uncomment to generate a default configuration file:
# save_conf(default_cfg, 'config.json')
