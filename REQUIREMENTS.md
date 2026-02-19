# Project Requirements — Traveling Ethiopia AI

This document outlines the necessary dependencies to run all parts of the project.

## 1. Core Python Requirements (Questions 1–4 + Visualizer)

The core logic and the interactive visualizer use **standard Python 3 libraries** and have **zero external pip dependencies**. 

- **Python Version**: 3.8+ recommended.
- **Included Libraries**: `json`, `os`, `collections`, `heapq`, `http.server`, `webbrowser`, `threading`, `subprocess`.

### Installation
No installation is required beyond Python itself. However, for a clean environment, you can use:
```bash
# Optional: Create a virtual environment
python3 -m venv venv
source venv/bin/activate

# (requirements.txt is currently empty but kept for standard practice)
pip install -r requirements.txt
```

---

## 2. Robotics Requirements (Question 5)

Question 5 involves a ROS 2 simulation. It requires a Linux environment (Ubuntu 22.04 recommended) or WSL2.

### System Dependencies
- **ROS 2 Distribution**: Humble Hawksbill
- **Simulator**: Gazebo Sim (formerly Ignition Gazebo)
- **Bridges**: `ros_gz` (ROS 2 / Gazebo Bridge)

### Required ROS 2 Packages
Ensure the following are installed:
```bash
sudo apt update
sudo apt install ros-humble-desktop
sudo apt install ros-humble-ros-gz
sudo apt install ros-humble-navigation2
sudo apt install ros-humble-nav2-bringup
```

### Python Packages for ROS
- `rclpy`
- `ament_python`

---

## 3. Visualizer Requirements

The interactive visualizer runs in the browser.
- **Web Browser**: Chrome, Firefox, or Edge (Modern version with ES6 support).
- **Desktop**: Optimized for desktop viewing (1024px width minimum).
