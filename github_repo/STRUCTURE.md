# Repository Structure Guide

This document explains the organization of the repository.

## 📂 Directory Tree

```
autonomous-precision-landing/
│
├── 📄 README.md                 # Main project documentation
├── 📄 LICENSE                   # MIT License
├── 📄 CONTRIBUTING.md           # Contribution guidelines
├── 📄 CHANGELOG.md              # Version history
├── 📄 CITATION.md               # How to cite this project
├── 📄 INSTALL.md                # Installation guide
├── 📄 SHOWCASE.md               # Portfolio highlights
├── 📄 requirements.txt          # Python dependencies
├── 📄 setup.py                  # Package installation script
├── 📄 .gitignore                # Git ignore rules
├── 📄 config.example.json       # Example configuration
│
├── 📁 src/                      # Source code
│   ├── main.py                  # Main entry point
│   ├── mission_control4.py      # Flight controller
│   ├── flow_and_detection_new4.py  # Vision processing
│   ├── serial_communication.py  # Hardware interface
│   ├── ObjectTracker.py         # Kalman filter
│   ├── DetectionStateMachine.py # State machine
│   ├── kalman_filter.py         # Basic Kalman
│   ├── lowPass.py               # Low-pass filter
│   ├── smoothTransition.py      # Interpolation
│   ├── threads.py               # Thread utilities
│   ├── load_conf.py             # Config loader
│   ├── log.py                   # Logging setup
│   ├── fix_filename.py          # Log rotation
│   ├── serial_ports.py          # Port detection
│   ├── bno_file.py              # IMU interface
│   ├── pid_change.py            # PID tuning utility
│   └── read_serial.py           # Serial monitor
│
├── 📁 docs/                     # Documentation
│   ├── ARCHITECTURE.md          # System design
│   ├── API.md                   # API reference
│   ├── ALGORITHMS.md            # Algorithm details
│   ├── TUNING_GUIDE.md          # Parameter tuning
│   ├── HARDWARE.md              # Hardware setup
│   ├── TROUBLESHOOTING.md       # Common issues
│   └── FAQ.md                   # Frequently asked questions
│
├── 📁 examples/                 # Example scripts
│   ├── simple_flight.py         # Basic flight demo
│   ├── test_camera.py           # Camera test
│   ├── test_serial.py           # Serial test
│   └── calibrate_camera.py      # Camera calibration
│
├── 📁 tests/                    # Unit tests
│   ├── test_kalman.py           # Kalman filter tests
│   ├── test_controllers.py      # Controller tests
│   ├── test_detection_sm.py     # State machine tests
│   └── test_integration.py      # Integration tests
│
├── 📁 .github/                  # GitHub configuration
│   └── workflows/
│       └── ci.yml               # CI/CD pipeline
│
├── 📁 assets/                   # Media files
│   └── images/
│       ├── demo.gif             # Demo animation
│       ├── architecture.png     # Architecture diagram
│       └── results.png          # Performance results
│
├── 📁 calibration/              # Calibration data
│   ├── camera_matrix.npz        # Camera intrinsics
│   └── distortion_coeffs.npz    # Lens distortion
│
├── 📁 config/                   # Configuration files
│   ├── config.json              # Main config
│   └── maindata.json            # Mission settings
│
├── 📁 logs/                     # Log files (gitignored)
│   ├── debug.log
│   ├── info.log
│   ├── warning.log
│   └── error.log
│
└── 📁 models/                   # ML models (gitignored)
    └── yolov5s.pt               # YOLO weights
```

## 📝 File Descriptions

### Root Level

| File | Purpose |
|------|---------|
| `README.md` | Project overview, features, quick start |
| `LICENSE` | MIT license text |
| `CONTRIBUTING.md` | How to contribute |
| `CHANGELOG.md` | Version history and updates |
| `CITATION.md` | Academic citation format |
| `INSTALL.md` | Detailed installation instructions |
| `SHOWCASE.md` | Portfolio/resume highlights |
| `requirements.txt` | Python package dependencies |
| `setup.py` | Python package installer |
| `.gitignore` | Files to exclude from git |
| `config.example.json` | Template configuration |

### src/ - Source Code

Core system implementation:
- **main.py**: Program entry point, orchestrates flight sequence
- **mission_control4.py**: Main controller, coordinates all subsystems
- **flow_and_detection_new4.py**: Computer vision pipeline
- **serial_communication.py**: Hardware communication layer
- **ObjectTracker.py**: Sensor fusion with Kalman filter
- **DetectionStateMachine.py**: Robust detection state machine

Utility modules:
- **kalman_filter.py**: Basic Kalman filter implementation
- **lowPass.py**: Low-pass filter for noise reduction
- **smoothTransition.py**: Value interpolation
- **threads.py**: Threading utilities
- **load_conf.py**: Configuration management
- **log.py**: Logging configuration
- **fix_filename.py**: Log file rotation
- **serial_ports.py**: Serial port detection

### docs/ - Documentation

Technical documentation:
- **ARCHITECTURE.md**: System design and components
- **API.md**: Function and class reference
- **ALGORITHMS.md**: Control theory and CV algorithms
- **TUNING_GUIDE.md**: Parameter optimization tips
- **HARDWARE.md**: Wiring and assembly instructions
- **TROUBLESHOOTING.md**: Common issues and solutions
- **FAQ.md**: Frequently asked questions

### examples/ - Example Scripts

Runnable examples:
- **simple_flight.py**: Minimal flight demonstration
- **test_camera.py**: Camera connectivity test
- **test_serial.py**: Serial communication test
- **calibrate_camera.py**: Camera calibration tool

### tests/ - Unit Tests

Test suite:
- **test_kalman.py**: Kalman filter tests
- **test_controllers.py**: LQR and PID tests
- **test_detection_sm.py**: State machine tests
- **test_integration.py**: End-to-end tests

### .github/ - GitHub Configuration

CI/CD setup:
- **workflows/ci.yml**: Automated testing pipeline

### assets/ - Media Files

Documentation media:
- **images/**: Screenshots, diagrams, results

## 🚀 Getting Started

1. **Read**: Start with `README.md`
2. **Install**: Follow `INSTALL.md`
3. **Configure**: Copy `config.example.json` to `config.json`
4. **Test**: Run examples in `examples/`
5. **Develop**: Explore source in `src/`
6. **Document**: Check `docs/` for details

## 📦 Installation

```bash
# Quick install
pip install -e .

# With development tools
pip install -e .[dev]

# With GPU support
pip install -e .[gpu]
```

## 🧪 Running Tests

```bash
# All tests
pytest tests/

# Specific test
pytest tests/test_kalman.py -v

# With coverage
pytest tests/ --cov=src
```

## 📚 Documentation

Generate documentation:
```bash
cd docs
sphinx-build -b html . _build
```

## 🤝 Contributing

See `CONTRIBUTING.md` for guidelines.

## 📄 License

MIT License - see `LICENSE` file.
