# Installation Guide

Complete guide for setting up the Autonomous Precision Landing System.

## 📋 Table of Contents
- [Hardware Requirements](#hardware-requirements)
- [Software Requirements](#software-requirements)
- [Installation Steps](#installation-steps)
- [Configuration](#configuration)
- [Verification](#verification)
- [Troubleshooting](#troubleshooting)

## 🔧 Hardware Requirements

### Minimum Requirements
| Component | Specification |
|-----------|--------------|
| **Drone** | Quadcopter with programmable flight controller |
| **Flight Controller** | Arduino/STM32 with serial interface |
| **Computer** | Raspberry Pi 4 (4GB RAM) or equivalent |
| **Camera** | USB camera, 640x480 @ 30fps minimum |
| **IMU** | BNO055 or MPU9250 (optional but recommended) |
| **Battery** | 3S LiPo, 2200mAh minimum |
| **Weight** | Total system < 2.5kg |

### Recommended Setup
- **Computer**: Raspberry Pi 4 (8GB RAM)
- **Camera**: Logitech C920 or similar (1080p @ 30fps)
- **IMU**: BNO055 (I2C interface)
- **Storage**: 32GB+ microSD card
- **Cooling**: Heatsinks + fan for Raspberry Pi

### Wiring Diagram
```
Flight Controller (UART)
    ├── TX → RX (Raspberry Pi GPIO 15)
    └── RX → TX (Raspberry Pi GPIO 14)

Camera (USB)
    └── USB port on Raspberry Pi

IMU (I2C)
    ├── SDA → GPIO 2 (Raspberry Pi)
    ├── SCL → GPIO 3 (Raspberry Pi)
    ├── VCC → 3.3V
    └── GND → Ground
```

## 💻 Software Requirements

### Operating System
- **Recommended**: Raspberry Pi OS (64-bit)
- **Alternative**: Ubuntu 20.04+ (for non-Pi systems)

### Python
- **Version**: 3.8 or higher
- **Package Manager**: pip

### Dependencies
See [requirements.txt](requirements.txt) for complete list

## 🚀 Installation Steps

### 1. Prepare Raspberry Pi

```bash
# Update system
sudo apt update && sudo apt upgrade -y

# Install system dependencies
sudo apt install -y \
    python3-pip \
    python3-opencv \
    libopencv-dev \
    i2c-tools \
    git

# Enable I2C and Serial
sudo raspi-config
# Navigate to: Interface Options → I2C → Enable
# Navigate to: Interface Options → Serial → Disable login shell, Enable serial port
```

### 2. Clone Repository

```bash
# Clone the repository
git clone https://github.com/yourusername/autonomous-precision-landing.git
cd autonomous-precision-landing

# Create virtual environment (recommended)
python3 -m venv venv
source venv/bin/activate  # On Windows: venv\Scripts\activate
```

### 3. Install Python Dependencies

```bash
# Upgrade pip
pip install --upgrade pip

# Install requirements
pip install -r requirements.txt

# Verify installation
python -c "import cv2; print(f'OpenCV: {cv2.__version__}')"
python -c "import numpy; print(f'NumPy: {numpy.__version__}')"
```

### 4. Configure Serial Port

```bash
# Find serial port
ls /dev/tty*  # Look for /dev/ttyUSB0 or /dev/ttyACM0

# Add user to dialout group (for serial access)
sudo usermod -a -G dialout $USER

# Logout and login for changes to take effect
```

### 5. Test Camera

```bash
# Test camera connection
python examples/test_camera.py

# Should display live video feed
# Press 'q' to quit
```

### 6. Configure System

```bash
# Copy example configurations
cp config.example.json config.json
cp maindata.example.json maindata.json

# Edit configurations
nano config.json      # Adjust control parameters
nano maindata.json    # Set mission settings
```

## ⚙️ Configuration

### config.json

**Essential parameters to configure:**

```json
{
  "mass": 2.5,                    // Your drone mass in kg
  "takeoff_altitude": 80,         // Takeoff height in cm
  "lqr_max_pwm": 400,            // Max PWM output
  "det_stability_range": 1,       // Position error threshold (cm)
  "opt_stability_range": 1        // Optical flow stability (cm)
}
```

### Camera Calibration

```bash
# Run calibration script (optional but recommended)
python scripts/calibrate_camera.py

# Follow on-screen instructions
# Calibration matrices saved to calibration/
```

### Flight Controller Setup

**Upload firmware to flight controller:**
1. Install Arduino IDE
2. Open `flight_controller/main.ino`
3. Select board and port
4. Upload firmware

## ✅ Verification

### 1. Test Serial Communication

```bash
python src/read_serial.py
```

Expected output:
```
=== Serial Monitor Started ===
 1: IMU: Roll=0.5 Pitch=-0.2 Yaw=180.3
 2: Baro: Alt=0 Pressure=1013.25
 3: Battery: 12.6V
```

### 2. Test Vision System

```bash
python examples/test_vision.py
```

Should display:
- Live camera feed
- Optical flow vectors
- Detection bounding boxes (if objects present)

### 3. Run Simple Flight Test (Simulation)

```bash
# Dry run without actual flight
python examples/simple_flight.py --simulate
```

### 4. Ground Test

**⚠️ PROPS OFF - SAFETY FIRST!**

```bash
# Test with motors disconnected
python src/main.py --ground-test
```

Verify:
- ✅ Camera initializes
- ✅ Optical flow computes
- ✅ Detection works
- ✅ Control commands sent
- ✅ Logs created

## 🐛 Troubleshooting

### Camera Not Detected

```bash
# Check USB devices
lsusb

# Test with v4l2
v4l2-ctl --list-devices

# Try different camera index
python examples/test_camera.py --camera 1
```

### Serial Port Permission Denied

```bash
# Add to dialout group
sudo usermod -a -G dialout $USER

# Or run with sudo (not recommended)
sudo python src/main.py
```

### OpenCV Import Error

```bash
# Install OpenCV properly
pip uninstall opencv-python
pip install opencv-python==4.5.5.64

# Or install from source
git clone https://github.com/opencv/opencv.git
cd opencv && mkdir build && cd build
cmake ..
make -j4
sudo make install
```

### ImportError: No module named 'serial'

```bash
pip install pyserial
# NOT pip install serial (wrong package!)
```

### Optical Flow Computation Slow

```bash
# Enable hardware acceleration (if available)
# Edit config.json:
"use_gpu": true

# Or reduce resolution
"camera_resolution": [320, 240]
```

### Detection Not Working

```bash
# Check YOLO model files
ls models/
# Should see: yolov5.pt or similar

# Download if missing
wget https://github.com/ultralytics/yolov5/releases/download/v6.0/yolov5s.pt -P models/
```

## 🔐 Security Notes

- Change default passwords
- Use SSH keys for remote access
- Keep system updated: `sudo apt update && sudo apt upgrade`
- Backup configurations regularly

## 📝 Next Steps

1. ✅ Verify all tests pass
2. 📖 Read [ARCHITECTURE.md](docs/ARCHITECTURE.md)
3. 🎓 Study [ALGORITHMS.md](docs/ALGORITHMS.md)
4. 🎮 Try [examples/simple_flight.py](examples/simple_flight.py)
5. ⚙️ Tune parameters using [TUNING_GUIDE.md](docs/TUNING_GUIDE.md)

## 🆘 Getting Help

- 📖 Check [FAQ](docs/FAQ.md)
- 🐛 Report issues on [GitHub Issues](https://github.com/yourusername/autonomous-precision-landing/issues)
- 💬 Join discussions on [GitHub Discussions](https://github.com/yourusername/autonomous-precision-landing/discussions)
- 📧 Email: your.email@example.com

## ✅ Installation Checklist

- [ ] Hardware assembled and wired
- [ ] Raspberry Pi OS installed
- [ ] Python 3.8+ installed
- [ ] Repository cloned
- [ ] Dependencies installed
- [ ] Serial port configured
- [ ] Camera tested
- [ ] Configuration files created
- [ ] Ground test completed
- [ ] Logs directory created
- [ ] All verification tests pass

Congratulations! You're ready to fly! 🚁
