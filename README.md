# sandbox-sub

> Part of [**sandbox-main**](https://gitlab.hs-coburg.de/look-andreas/sandbox-main).

This repo is part of **sandbox-main**, used for educational purposes. It is a small
example of a Python + ROS 2 project wired up with [Poetry](https://python-poetry.org/)
for dependency management and a GitLab CI pipeline that runs the tests automatically.

Use it as a reference for how a ROS 2 component is structured, tested, and validated in CI.

---

## Project layout

```
sandbox-sub/
├── src/                      # the package code (importable as `src`)
│   ├── __init__.py
│   └── utils.py              # plain-Python helpers, e.g. number_squared()
├── tests/
│   ├── test_component.py     # pure-Python tests (no ROS needed)
│   └── ros2/                 # ROS 2 node tests (need rclpy / a sourced ROS env)
│       ├── __init__.py
│       ├── conftest.py       # session fixture: rclpy.init() / rclpy.shutdown()
│       └── test_node_basics.py
├── pyproject.toml            # dependencies + project metadata (Poetry)
├── poetry.lock               # exact, reproducible dependency versions
└── .gitlab-ci.yml            # the CI pipeline
```

**Why tests are split into two places** — this is the key idea:

- `tests/test_component.py` tests plain Python. It does **not** import any ROS module,
  so it can run in a normal Python environment.
- `tests/ros2/` tests real ROS 2 nodes using `rclpy`. These only work when the ROS 2
  environment is *sourced* (see below). The `conftest.py` fixture starts and stops the
  ROS context so each test can create nodes without managing that itself.

Keeping them apart means the pure-Python tests stay fast and ROS-free, while the ROS
tests get the full environment they need.

---

## Running it locally

You need Python 3.12+ and Poetry installed.

```bash
poetry install                      # create the venv and install dependencies
poetry run pytest tests/test_component.py   # run the pure-Python tests
```

To run the ROS 2 tests you must be on a machine with **ROS 2 Jazzy** installed and
source its environment first, so that `rclpy` and friends are importable:

```bash
source /opt/ros/jazzy/setup.bash    # makes rclpy / std_msgs available
poetry run pytest tests/ros2/
```

If you don't have ROS 2 installed, the CI runs these tests for you (see next section).

---

## The CI pipeline (`.gitlab-ci.yml`)

Every push runs the pipeline on GitLab using the official `ros:jazzy` Docker image
(Ubuntu 24.04 with ROS 2 Jazzy preinstalled). There is one stage, `component-test`,
with two jobs that mirror the two test folders.

Both jobs install Poetry the same way, then differ only in how they run pytest:

| Job | What it runs | ROS environment? |
|-----|--------------|------------------|
| `python-component-test` | `tests/test_component.py` | **No** — pure Python |
| `ros-component-test`    | `tests/ros2/`            | **Yes** — sources `setup.bash` first |

The shared setup in each job:

```yaml
before_script:
  - apt-get update -qq && apt-get install -y -qq pipx python-is-python3
  - pipx install poetry
  - export PATH="/root/.local/bin:$PATH"
  - poetry config virtualenvs.in-project true   # build the venv in ./.venv
  - poetry install
```

The ROS job adds one extra line before pytest:

```yaml
script:
  - source /opt/ros/jazzy/setup.bash   # puts rclpy/std_msgs on the Python path
  - poetry run pytest tests/ros2/
```

That `source` line is what makes `import rclpy` work. Without it, the ROS tests fail
with `ModuleNotFoundError: No module named 'rclpy'`. The pure-Python job deliberately
does **not** source it, so ROS stays out of the way.

The pipeline also caches the `.venv/` directory keyed on `poetry.lock`, so dependencies
are only reinstalled when they actually change — repeat runs are much faster.

---

## ROS 2 notes & gotchas

A few things that trip people up in a ROS 2 + Poetry + pytest project:

- **Source the environment for ROS code.** `rclpy`, `std_msgs`, etc. are provided by
  the ROS installation, not by Poetry/PyPI. They are only importable after
  `source /opt/ros/jazzy/setup.bash`.

- **Pin pytest below 9.1.** ROS Jazzy ships a `launch_testing` pytest plugin written for
  an older pytest API. pytest **9.1+** tightened plugin validation and rejects it at
  startup with a `PluginValidationError`. This repo pins `pytest (>=9.0.2,<9.1)` to avoid
  that. If you bump pytest later and the ROS job suddenly fails before any test runs,
  this is why.

- **Initialise the ROS context once.** The `conftest.py` in `tests/ros2/` provides a
  session-scoped, autouse fixture that calls `rclpy.init()` before the tests and
  `rclpy.shutdown()` after. That's why the individual tests can just do
  `Node("...")` without initialising ROS themselves.
