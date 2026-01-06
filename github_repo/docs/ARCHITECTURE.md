# System Architecture

## Overview

This document describes the high-level architecture of the Autonomous Precision Landing System.

## Component Hierarchy

```
┌─────────────────────────────────────────────────────────────┐
│                        Main Program                         │
│                         (main.py)                           │
└───────────────────────────┬─────────────────────────────────┘
                            │
                            ▼
┌─────────────────────────────────────────────────────────────┐
│                    Mission Controller                        │
│                  (mission_control4.py)                       │
│  - State machine management                                  │
│  - Flight mode coordination                                  │
│  - Safety monitoring                                         │
└──┬────────────┬────────────┬────────────┬────────────┬─────┘
   │            │            │            │            │
   ▼            ▼            ▼            ▼            ▼
┌──────┐  ┌─────────┐  ┌──────────┐  ┌─────────┐  ┌─────┐
│Camera│  │Optical  │  │Detection │  │Serial   │  │IMU  │
│Module│  │Flow     │  │Module    │  │Comm     │  │     │
└──────┘  └─────────┘  └──────────┘  └─────────┘  └─────┘
```

## Core Components

### 1. Mission Controller (`mission_control4.py`)

**Responsibilities:**
- Overall system coordination
- State machine management
- Safety checks
- Telemetry logging

**Key Methods:**
- `arm_and_takeoff()`: Initialize flight
- `fly_xy()`: Navigate to position
- `start_detection()`: Activate tracking
- `start_descent()`: Begin landing sequence

### 2. Vision Processing (`flow_and_detection_new4.py`)

**Modules:**
- **Optical Flow**: Dense flow calculation
- **Object Detection**: YOLO integration
- **Coordinate Transform**: Pixel to world space

**Processing Pipeline:**
```
Camera Frame → Undistort → ROI Extract → 
  ├─→ Optical Flow → Velocity Estimate
  └─→ YOLO Detection → Position Estimate
         ↓
    Kalman Fusion → Control Input
```

### 3. State Estimation

#### Object Tracker (`ObjectTracker.py`)
- Dual-source Kalman filter
- Fuses optical flow + detection
- Provides smooth position/velocity estimates

#### Detection State Machine (`DetectionStateMachine.py`)
- Confirms detections before acting
- Handles occlusions gracefully
- Prevents false positive reactions

### 4. Control Systems

#### LQR Controller
```python
# State: x = [position, velocity]
# Cost: J = ∫ (x'Qx + u'Ru) dt
# Gain: K = R^(-1)B'P
# Control: u = -Kx
```

#### PID Controller
```python
# Cascaded control:
# Position loop: e_pos → v_desired
# Velocity loop: e_vel → control_output
```

### 5. Communication Layer (`serial_communication.py`)

**Protocol:**
```
Command: "ctrl|state|roll|pitch|throttle|yaw\n"
Telemetry: Continuous stream from flight controller
```

**Hardware Interface:**
- Baud rate: 250000
- Auto-detection of serial port
- Graceful reconnection

## Data Flow

### Normal Flight

```
Sensors → Vision Processing → State Estimation → Controller → Actuators
   ↓           ↓                    ↓              ↓            ↓
Logging ← Telemetry ← State Monitor ← Safety Check ← Commands
```

### Detection Mode

```
Camera → YOLO Detection → State Machine → Kalman Filter
   ↓                          ↓              ↓
Optical Flow → Velocity → Fusion → LQR → Control
```

## Threading Model

### Main Thread
- System initialization
- High-level state machine
- Safety monitoring

### Camera Thread
- Continuous frame capture
- Frame buffering
- FPS management

### Optical Flow Thread
- Dense flow computation
- Feature tracking
- Position estimation

### Detection Thread
- YOLO inference
- Bounding box tracking
- State machine updates

### Telemetry Thread
- Serial communication
- Data logging
- Status updates

## State Machine

```
[IDLE] → [ARMED] → [TAKEOFF] → [NAVIGATING]
                                     ↓
[LANDED] ← [LANDING] ← [DESCENDING] ← [TRACKING]
```

### State Transitions

| From | To | Trigger |
|------|-----|---------|
| IDLE | ARMED | `arm_and_takeoff()` |
| ARMED | TAKEOFF | Motors armed |
| TAKEOFF | NAVIGATING | Target altitude reached |
| NAVIGATING | TRACKING | Detection confirmed |
| TRACKING | DESCENDING | `start_descent()` |
| DESCENDING | LANDING | Near ground |
| LANDING | LANDED | Motors disarmed |

## Safety Mechanisms

### Watchdogs
- Vision processing timeout (500ms)
- Control loop timeout (100ms)
- Telemetry timeout (1000ms)

### Failsafes
- Loss of optical flow → Detection-only mode
- Loss of detection → Optical flow hold
- Loss of both → Emergency land

### Limits
- Maximum roll/pitch: ±30°
- Maximum velocity: 2 m/s
- Maximum altitude: 2 m
- Minimum battery: 20%

## Performance Characteristics

| Metric | Value |
|--------|-------|
| Control frequency | 50 Hz |
| Vision processing | 30 FPS |
| Detection latency | <50 ms |
| Position accuracy | ±2 cm |
| Velocity estimation | ±5 cm/s |

## Coordinate Systems

### Image Frame
- Origin: Top-left corner
- X-axis: Right (columns)
- Y-axis: Down (rows)

### Body Frame (NED)
- X-axis: Forward (North)
- Y-axis: Right (East)
- Z-axis: Down

### Control Frame
- Roll: Right wing down (positive)
- Pitch: Nose up (positive)
- Yaw: Clockwise (positive)

## Configuration Management

### Static Configuration
- `config.json`: Control parameters
- `maindata.json`: Mission settings
- Calibration matrices

### Dynamic Configuration
- Runtime PID tuning
- Adaptive LQR gains
- Altitude-dependent parameters

## Extensibility Points

### Adding New Sensors
1. Create sensor interface in `src/sensors/`
2. Add to `MissionControl.__init__()`
3. Integrate with state estimation

### New Detection Models
1. Implement in `flow_and_detection_new4.py`
2. Follow `YOLODetector` interface
3. Update state machine if needed

### Custom Control Laws
1. Inherit from base controller
2. Implement `compute_control()`
3. Register in `MissionControl`

## Dependencies

### Core
- Python 3.8+
- OpenCV 4.5+
- NumPy 1.20+

### Optional
- TensorFlow (for custom models)
- ROS (for integration)
- Matplotlib (for visualization)

## Future Architecture Plans

### Modular Design
- Plugin-based sensor system
- Swappable control algorithms
- Configurable state machines

### Distributed Computing
- Offload detection to GPU server
- Cloud telemetry storage
- Multi-drone coordination

### Simulation Integration
- Gazebo/AirSim support
- Hardware-in-the-loop testing
- Virtual environment training
