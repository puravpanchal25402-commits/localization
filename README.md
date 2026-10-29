# SwachhBot Localization Module

The **Localization Module** for the **SwachhBot** project is a ROS 2 package responsible for estimating the robot's pose and state. It fuses data from the **OptiTrack motion capture system** (vehicle position) and **wheel encoder velocity** measurements to provide accurate real-time localization information for downstream navigation and decision-making modules.

---

## 📖 Overview

The localization node combines measurements from:

- **OptiTrack System** – Provides the robot's ground-truth position (`x`, `y`).
- **Wheel Encoders** – Provide vehicle velocity information.

The estimated robot state is published as a ROS 2 Odometry message for use by other modules in the SwachhBot system.

---

## 📦 Dependency Management

This project uses **Poetry** for dependency management, ensuring reproducible development environments across different systems.

---

## 🚀 Quick Start

### Prerequisites

Before running the project, ensure the following are installed:

- ROS 2 Humble
- Python 3.10
- Poetry

---

## 🔧 Installation

Clone the repository into your ROS 2 workspace:

```bash
git clone <repository_url>
```

Install the project dependencies:

```bash
poetry install
```

Activate the Poetry virtual environment:

```bash
source .venv/bin/activate
```

---

## ▶️ Running the Localization Node

Run the localization node using:

```bash
ros2 run localisation localisation_node
```

---

## 📁 Project Layout

```text
swachhbot_Localization/
├── localisation/               # Source code
│   ├── __init__.py
│   └── localisation_node.py    # Main localization logic
├── test/                       # Unit and integration tests
│   ├── conftest.py
│   └── test_localisation.py
├── resource/                   # ROS 2 package resources
├── pyproject.toml              # Poetry configuration
├── poetry.lock                 # Locked dependencies
├── package.xml                 # ROS 2 package manifest
├── setup.py                    # Package setup
└── .gitlab-ci.yml              # GitLab CI pipeline
```

---

## 📡 ROS 2 Interface

### Subscribed Topics

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/pose_modelcars` | `mocap_msgs/RigidBodies.msg` | Ground-truth vehicle position (`x`, `y`) from the OptiTrack system |
| `/ackermann_drive_feedback` | `ackermann_msgs/msg/AckermannDrive.msg` | Vehicle velocity input from wheel encoders |

### Published Topics

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/localization/vehicle_state` | `nav_msgs/msg/Odometry.msg` | Estimated vehicle pose and state |

---

## 🧪 Testing

Run the complete test suite using:

```bash
poetry run pytest
```

The test suite includes:

- Unit tests
- Integration tests
- flake8 checks
- pep257 documentation checks
- Copyright checks

---

## ✅ Code Quality & CI/CD

This project follows standard Python and ROS 2 development practices.

- **CI/CD:** Automated GitLab CI pipelines (`.gitlab-ci.yml`)
- **Linting:** `flake8`
- **Documentation Style:** `pep257`

---

## 👨‍💻 Author

**Prajeeth**

---

## 📄 License

This project is developed as part of the **SwachhBot academic project**. Refer to the associated course or project documentation for licensing information.