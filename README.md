# 🚁 Autonomous Precision Landing System

<div align="center">

![Python](https://img.shields.io/badge/Python-3.8+-blue.svg)
![OpenCV](https://img.shields.io/badge/OpenCV-4.5+-green.svg)
![License](https://img.shields.io/badge/License-MIT-yellow.svg)
![Status](https://img.shields.io/badge/Status-Active-success.svg)

**An advanced autonomous drone system with vision-based precision landing capabilities**

[Features](#-features) • [Demo](#-demo) • [Installation](#-installation) • [Usage](#-usage) • [Documentation](#-documentation)

</div>

---

## 🎯 Overview

A complete autonomous flight control system that enables drones to:
- Navigate using optical flow and IMU fusion
- Detect and track objects in real-time using YOLO
- Maintain precise positioning with dual Kalman filter fusion
- Execute controlled precision landings on moving or static targets

This system demonstrates advanced robotics concepts including sensor fusion, state estimation, optimal control (LQR), and computer vision integration.

## ✨ Features

### 🔍 Vision Processing
- **Dense Optical Flow**: Real-time motion tracking using Farneback algorithm
- **Object Detection**: YOLO-based detection with custom tracking
- **Dual Kalman Filtering**: Fuses optical flow and detection measurements
- **Adaptive Tracking**: Robust state machine handles occlusions and false positives

### 🎮 Control Systems
- **LQR Control**: Optimal state-feedback control for smooth flight
- **Cascaded PID**: Position and velocity control loops
- **Altitude-Adaptive**: Parameters adjust based on flight height
- **Multi-Mode**: Switches between optical flow and detection-based control

### 🛡️ Safety & Reliability
- **State Machine**: Prevents false positive detections
- **Failsafe Mechanisms**: Graceful degradation on sensor loss
- **Comprehensive Logging**: Multi-level logging for debugging
- **Emergency Stop**: Immediate system shutdown capability

### 📊 Performance
- 30+ FPS vision processing
- <50ms control loop latency
- ±2cm position accuracy (at 80cm altitude)
- Tracks targets up to 5 m/s velocity

## 🎬 Demo

### Autonomous Flight Sequence
```
Takeoff → Navigate → Detect Target → Track → Precision Land
```

### Sample Flight Pattern
```python
# Initialize system
mc = MissionControl(communicator)
mc.arm_and_takeoff(80)  # Takeoff to 80cm

# Navigate to target area
mc.fly_xy(-50, 0)  # Move left 50cm
mc.fly_xy(50, 0)   # Return to center

# Start tracking
mc.start_detection()
mc.start_descent(-600)  # Descend at 600cm/min
```

## 🚀 Quick Start

### Prerequisites
```bash
# Hardware Requirements
- Quadcopter with flight controller (Arduino/STM32)
- Raspberry Pi 4 (or equivalent)
- USB Camera (30+ FPS)
- IMU sensor (BNO055 recommended)
- Serial connection to flight controller

# Software Requirements
- Python 3.8+
- OpenCV 4.5+
- NumPy
- PySerial
```

### Installation

1. **Clone the repository**
```bash
git clone https://github.com/yourusername/autonomous-precision-landing.git
cd autonomous-precision-landing
```

2. **Install dependencies**
```bash
pip install -r requirements.txt
```

3. **Configure system**
```bash
# Edit configuration files
nano config.json      # Control parameters
nano maindata.json    # Mission settings
```

4. **Test connection**
```bash
python examples/test_serial.py
python examples/test_camera.py
```

### Basic Usage

```bash
# Run the full autonomous system
python src/main.py

# Or use individual components
python src/read_serial.py    # Monitor telemetry
python src/pid_change.py     # Tune PID parameters
```

## 📁 Project Structure

```
autonomous-precision-landing/
├── src/                          # Source code
│   ├── main.py                   # Main entry point
│   ├── mission_control4.py       # Flight control core
│   ├── flow_and_detection_new4.py # Vision processing
│   ├── serial_communication.py   # Hardware interface
│   ├── ObjectTracker.py          # Kalman filter tracker
│   ├── DetectionStateMachine.py  # Tracking state machine
│   └── utils/                    # Utility modules
│       ├── kalman_filter.py
│       ├── lowPass.py
│       ├── smoothTransition.py
│       └── ...
├── docs/                         # Documentation
│   ├── API.md                    # API reference
│   ├── ARCHITECTURE.md           # System design
│   ├── ALGORITHMS.md             # Algorithm details
│   └── TUNING_GUIDE.md          # Parameter tuning
├── examples/                     # Example scripts
│   ├── test_serial.py
│   ├── test_camera.py
│   └── simple_flight.py
├── tests/                        # Unit tests
├── config.json                   # Configuration file
├── requirements.txt              # Python dependencies
└── README.md                     # This file
```

## 🔧 Configuration

### Control Parameters
```json
{
  "opt_control_method": "lqr",
  "det_control_method": "lqr",
  "mass": 2.5,
  "Q_opt": [32.0, 12.0],
  "R_opt": 10
}
```

### Mission Settings
```json
{
  "arm_and_takeoff": 80,
  "fly": [
    "mc.fly_xy(0, 50)",
    "mc.fly_xy(50, 0)"
  ]
}
```

See [docs/CONFIGURATION.md](docs/CONFIGURATION.md) for detailed parameter descriptions.

## 📊 System Architecture

```
┌─────────────────────────────────────────────────────────┐
│                     Main Controller                      │
│                   (mission_control4.py)                  │
└──┬────────────┬────────────┬────────────┬──────────────┘
   │            │            │            │
   ▼            ▼            ▼            ▼
┌──────┐  ┌─────────┐  ┌──────────┐  ┌─────────┐
│Camera│  │Optical  │  │Detection │  │ Serial  │
│Thread│  │  Flow   │  │  Control │  │  Comm   │
└───┬──┘  └────┬────┘  └────┬─────┘  └────┬────┘
    │          │            │             │
    └──────────┴────────────┴─────────────┘
                    │
                    ▼
            ┌──────────────┐
            │    Drone     │
            │   Hardware   │
            └──────────────┘
```

## 🧪 Testing

Run unit tests:
```bash
python -m pytest tests/
```

Run integration tests:
```bash
python tests/integration_test.py
```

Test specific components:
```bash
python tests/test_kalman.py
python tests/test_controllers.py
```

## 📖 Documentation

- **[API Reference](docs/API.md)** - Complete API documentation
- **[Architecture Guide](docs/ARCHITECTURE.md)** - System design and components
- **[Algorithm Details](docs/ALGORITHMS.md)** - Control theory and CV algorithms
- **[Tuning Guide](docs/TUNING_GUIDE.md)** - Parameter optimization tips
- **[Hardware Setup](docs/HARDWARE.md)** - Wiring and assembly
- **[Troubleshooting](docs/TROUBLESHOOTING.md)** - Common issues and solutions

## 🎓 Technical Details

### Control Algorithms

**LQR (Linear Quadratic Regulator)**
```
Minimizes: J = ∫ (x'Qx + u'Ru) dt
Optimal gain: K = R^(-1)B'P
Control law: u = -Kx
```

**Kalman Filter State Estimation**
```
State: x = [x, y, vx, vy]'
Predict: x̂[k|k-1] = Fx̂[k-1]
Update: x̂[k] = x̂[k|k-1] + K(z - Hx̂[k|k-1])
```

### Sensor Fusion
- Optical flow provides high-frequency velocity measurements
- Object detection provides low-frequency position measurements
- Dual Kalman filter fuses both sources optimally

## 🤝 Contributing

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines.

### Areas for Contribution
- Multi-target tracking
- 3D position estimation
- Machine learning-based detection
- Simulation environment
- Additional sensor support

## 📝 License

This project is licensed under the MIT License - see [LICENSE](LICENSE) file for details.

## 🙏 Acknowledgments

- OpenCV community for computer vision tools
- YOLO authors for object detection framework
- Control theory references from Modern Control Engineering by Ogata

## 📧 Contact

**Your Name** - [your.email@example.com](mailto:your.email@example.com)

Project Link: [https://github.com/yourusername/autonomous-precision-landing](https://github.com/yourusername/autonomous-precision-landing)

LinkedIn: [your-linkedin-profile](https://linkedin.com/in/yourprofile)

## 📈 Project Status

- ✅ Core functionality complete
- ✅ Vision processing optimized
- ✅ Control algorithms tested
- 🔄 Multi-drone support (in progress)
- 📋 ROS integration (planned)
- 📋 Web dashboard (planned)

## ⭐ Star History

If you find this project useful, please consider giving it a star! It helps others discover the project.

---

<div align="center">
Made with ❤️ for autonomous robotics
</div>
