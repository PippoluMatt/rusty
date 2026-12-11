# AGENTS.md

## System Overview
This repository contains the control, simulation, and navigation software for a **TWSBR (Two-Wheeled Self-Balancing Robot)** / **TWIP (Two-Wheeled Inverted Pendulum)**.
The system is an inherently unstable mobile robot with two coaxial wheels and a center of mass located above the wheel axle, maintaining vertical equilibrium using inverted pendulum dynamics.

## Tech Stack

- **Core Robotics Framework**
    - ROS 2 Lyrical – Primary robotics middleware for communication, nodes, and system orchestration
    - ros2_control – Hardware abstraction layer and real-time controller framework
- **C++ Version**
    - C++ 20
- **Python Version**
    - Python 3.14.4
- **Navigation & Motion Planning**
    - Nav2 (Navigation 2) – Autonomous navigation (SLAM, path planning, obstacle avoidance)
    - MoveIt 2 – Motion planning and manipulation for robotic arms
- **Visualization and debugging**
    - RViz2
- **Physinc Simulator**
    - Mujoco 4.1.0
- **Lidar Sensor**
    - ldlidar LD19P SDK

## Development & AI Agent Guidelines
- **Real-Time Constraints:** Any changes to nodes inside the balancing loop (IMU reading, PID/LQR computation, motor command publishing) must avoid dynamic memory allocations, blocking calls, or excessive logging to preserve loop frequency (typical target $\ge 100\text{--}500\text{ Hz}$).
- **ROS 2 Conventions:**
  - Adhere to REP-103 (SI units: meters, radians, seconds) and REP-105 (coordinate frames: `base_link`, `odom`, `map`).
  - Follow the right-hand rule: X-axis points forward, Z-axis points upward; pitching forward corresponds to a positive rotation around the Y-axis.
- **Safety Fail-Safe:** Keep the tilt-limit safety check active (e.g., automatic motor shutoff if $|\theta| > 35^\circ\text{--}45^\circ$) to prevent hardware damage if balance is lost.
- **Testing:** Validate system stability in simulation before deploying changes to controller gains or kinematic/dynamic parameters in URDF/Xacro files.

## Naming Conventions
- Every package starts with {PROJECT_NAME}_<package_type> (e.g launch package `rusty_bringup`, descritpion package `edgerunner_description`)
- Python modules: `snake_case.py` (e.g., `scan_merger.py`)
- Launch files: `name.launch.xml`, `name.launch.py`
- URDF/Xacro: `snake_case.xacro` (e.g., `sweeper.xacro`, `macros.xacro`)
- Configuration: `snake_case.yaml` (e.g., `nav2_params.yaml`, `ekf_config.yaml`)
- Package manifests: `package.xml`, `setup.py`, `setup.cfg`, `CMakeLists.txt`
- Ros2 Nodes: `function-node.py`, `function-node.cpp` (e.g., `video_capture_publisher.cpp`, `camera_lifecycle.cpp`)
- Topics: `/snake_case` (e.g., `/image_raw`)
- Classes: `PascalCase` (e.g., `ArmHardwareInterface`, `PathPlanner`)
- Functions & Variables: `snake_case` (e.g., `void process_scan()`, `int velocity_limit`, `def process_scan()`)
- C++ constants: `kPascalCase` (e.g., `kMaxRetries`)
- Python constants: `UPPER_CASE` (e.g., `MAX_RETRIES`)
- Message, Service, Action types: `PascalCase` (e.g., `PoseStamped`, `NavigateToPose`)
- 4-space indentation for Python/C++
- 2-space indentation for XML/YAMLmp