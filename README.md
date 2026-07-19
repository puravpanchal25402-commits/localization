# SwachhBot Localization Module

📝 Overview

This repository contains the Localization Module for the SwachhBot project. The Localization Module is a ROS 2 node responsible for estimating the robot's pose and state. It fuses data from the OptiTrack system (vehicle position x & y) and wheel encoders (velocity) to provide accurate real-time localization data for downstream navigation and decision-making modules.
---

📦 Dependency Management
This project uses Poetry for dependency management to ensure reproducible environments across different systems.

🚀 Quick Start

1.  Prerequisites
ROS 2: Jazzy.
Python: 3.12.
Poetry: For dependency management.

2.  Installation
Clone the repository into your workspace.

Install dependencies using Poetry:
Bash
poetry install

Activate the environment:
Bash
source .venv/bin/activate

▶️ Running the Node
You can run the localization node directly using ROS 2 commands:
Bash
ros2 run localisation localisation_node

## Project layout

```
swachhbot_Localization/
├── localisation/               # Source code
│   ├── __init__.py
│   └── localisation_node.py    # Main localization logic
├── test/                       # Unit and integration tests
│   ├── conftest.py
│   └── test_localisation.py
├── resource/                   # ROS2 package resources
├── pyproject.toml              # Poetry configuration
├── poetry.lock                 # Locked dependencies
├── package.xml                 # ROS2 manifest
├── setup.py                    # Package setup
└── .gitlab-ci.yml              # GitLab CI pipeline
```
📡 ROS 2 Interface
Subscribed Topics
Topic                           Message Type                                     Description
/pose_modelcars                 mocap_msgs/RigidBodies.msg                       Ground truth position (x, y) from OptiTrack
/ackermann_drive                ackermann_msgs/msg/AckermannDrive.msg            Velocity input from wheel encoders

Published Topics
Topic                           Message Type                                     Description
/localization/vehicle_state     nav_msgs/msg/Odometry.msg                        Current estimated pose of the robot

🧪 Testing
The project includes a robust testing suite to ensure code quality and compliance. You can run the tests using pytest:
Bash
# Run all tests (localisation, flake8, pep257, copyright)
poetry run pytest

✅ Code Quality & CI/CD

CI/CD: The project uses GitLab CI pipelines defined in .gitlab-ci.yml.
Linting: This project enforces strict coding standards using flake8 and pep257 (docstring conventions).

👨‍💻 Authors
Prajeeth

📄 License
This project is part of the SwachhBot academic project. Refer to course or project documentation for licensing information.
