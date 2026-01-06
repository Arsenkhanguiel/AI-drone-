"""
Setup script for Autonomous Precision Landing System
"""

from setuptools import setup, find_packages

with open("README.md", "r", encoding="utf-8") as fh:
    long_description = fh.read()

with open("requirements.txt", "r", encoding="utf-8") as fh:
    requirements = [line.strip() for line in fh if line.strip() and not line.startswith("#")]

setup(
    name="autonomous-precision-landing",
    version="1.0.0",
    author="Your Name",
    author_email="your.email@example.com",
    description="Autonomous drone precision landing system with vision-based control",
    long_description=long_description,
    long_description_content_type="text/markdown",
    url="https://github.com/yourusername/autonomous-precision-landing",
    project_urls={
        "Bug Tracker": "https://github.com/yourusername/autonomous-precision-landing/issues",
        "Documentation": "https://github.com/yourusername/autonomous-precision-landing/blob/main/docs",
        "Source Code": "https://github.com/yourusername/autonomous-precision-landing",
    },
    classifiers=[
        "Development Status :: 5 - Production/Stable",
        "Intended Audience :: Science/Research",
        "Intended Audience :: Developers",
        "Topic :: Scientific/Engineering :: Artificial Intelligence",
        "Topic :: Scientific/Engineering :: Image Recognition",
        "Topic :: System :: Hardware :: Hardware Drivers",
        "License :: OSI Approved :: MIT License",
        "Programming Language :: Python :: 3",
        "Programming Language :: Python :: 3.8",
        "Programming Language :: Python :: 3.9",
        "Programming Language :: Python :: 3.10",
        "Operating System :: POSIX :: Linux",
        "Operating System :: Microsoft :: Windows",
        "Operating System :: MacOS",
    ],
    packages=find_packages(where="src"),
    package_dir={"": "src"},
    python_requires=">=3.8",
    install_requires=requirements,
    extras_require={
        "dev": [
            "pytest>=7.0.0",
            "pytest-cov>=3.0.0",
            "flake8>=4.0.0",
            "black>=22.0.0",
            "isort>=5.10.0",
            "mypy>=0.950",
        ],
        "docs": [
            "sphinx>=4.5.0",
            "sphinx-rtd-theme>=1.0.0",
        ],
        "gpu": [
            "ultralytics>=8.0.0",
            "torch>=1.10.0",
            "torchvision>=0.11.0",
        ],
    },
    entry_points={
        "console_scripts": [
            "precision-landing=main:main",
            "landing-monitor=read_serial:main",
            "landing-tune=pid_change:main",
        ],
    },
    include_package_data=True,
    keywords=[
        "drone",
        "UAV",
        "autonomous",
        "computer vision",
        "kalman filter",
        "LQR",
        "control systems",
        "robotics",
        "precision landing",
        "optical flow",
        "object detection",
    ],
)
