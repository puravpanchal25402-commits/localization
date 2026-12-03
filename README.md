> **About this repository**
> Localization module of the SwachhBot autonomous robot project (M.Eng. Autonomous Driving, Hochschule Coburg), user story M4-US2 (Tracking) by Purav Panchal and Sai Ganesh Sudigali.
> **My part:** design and implementation of the Extended Kalman Filter and the ROS 2 localization node: CTRV motion model, process noise model (Φ·Qc·Φᵀ·Δt), OptiTrack and wheel-encoder fusion, offline simulation and tuning on the real car. I also contributed to the evaluation experiments together with Sai Ganesh Sudigali.
> Original repository (university GitLab): https://gitlab.hs-coburg.de/swachhbot/swachhbot_localization

# SwachhBot Localization Module

The **Localization Module** of the **SwachhBot** project is a ROS 2 package that estimates the pose of the robot and its derivatives. It fuses the pose from the **OptiTrack motion capture system** with the speed of the **wheel encoder** in an **Extended Kalman Filter (EKF)** and publishes all estimated states as one ROS 2 `Odometry` message for the other modules (for example the controller).

This repository documents the user story **M4-US2: Tracking**. The full documentation (concept, implementation, experiments, results, live demo) is in this README.

## Contents

1. [Overview](#overview)
2. [User story M4-US2: Tracking](#user-story-m4-us2-tracking)
3. [Acceptance criteria](#acceptance-criteria)
4. [How we worked](#how-we-worked)
5. [Functional description](#functional-description)
6. [Interface description](#interface-description)
7. [Experiments](#experiments)
8. [Results](#results)
9. [Live demo in the model city](#live-demo-in-the-model-city)
10. [Main conclusions](#main-conclusions)
11. [Limitations and next steps](#limitations-and-next-steps)
12. [Tools and how to reproduce](#tools-and-how-to-reproduce)
13. [Installation and running](#installation-and-running)
14. [Testing and CI](#testing-and-ci)
15. [Project layout](#project-layout)
16. [References, AI usage and license](#references-ai-usage-and-license)

---

## Overview

The localization node combines two sensors:

- **OptiTrack** - pose of the robot in the map frame: position `x`, `y` and heading `θ`.
- **Wheel encoder** - forward speed `v`.

From these it estimates five states: `x`, `y`, `θ`, `v` and the angular velocity `ω` (which has no sensor and is estimated by the filter). The estimate is published on `/localization/vehicle_state` (20 Hz).

---

## User story M4-US2: Tracking

> As a developer, I want to track my vehicle so that I know the current pose and its derivatives.

**Responsible:** Purav Panchal, Sai Ganesh Sudigali

**Related documents:**

- Design document: [Tracking concept using Kalman Filter (updated)](docs/Tracking_concept_using_Kalman_Filter_updated.pdf)
- Filter code: [`localisation/ekf_math.py`](localisation/ekf_math.py)
- ROS 2 node: [`localisation/localisation_node.py`](localisation/localisation_node.py)
- Evaluation, noise analysis and live demo scripts: [`tools/`](tools/)
- Experiment plots: [`docs/experiments/`](docs/experiments/)
- GitLab issue: M4-US2: TRACKING (swachhbot#30) - [user stories of the swachhbot group](https://gitlab.hs-coburg.de/groups/swachhbot/-/work_items?sort=created_date&state=opened&first_page_size=20)

---

## Acceptance criteria

| Acceptance criterion | Where |
|----------------------|-------|
| The tracking concept from M3 is updated according to the feedback | [Design document](docs/Tracking_concept_using_Kalman_Filter_updated.pdf), summary in [Functional description](#functional-description) |
| A Kalman Filter is implemented in the localization component so that the robot estimates the agreed state variables | [Functional description](#functional-description), [Interface description](#interface-description) |
| OptiTrack and encoder are used as sensors | [Sensors and parameters](#sensors-and-parameters), [Interface description](#interface-description) |
| The scenarios static, straight forward driving and circular movement are tested | [Data](#data), [Results](#results) |
| The algorithm is evaluated with OptiTrack data + generated noise, and the effect of changing the process and measurement noise is shown | [Experiments](#experiments), [Results](#results) |
| The result of the evaluation is documented | this README |
| The estimation of all state variables is shown in the model city | [Live demo in the model city](#live-demo-in-the-model-city) |

---

## How we worked

1. **Concept.** We updated the tracking concept from M3 with the feedback: coordinate frames, the CTRV motion model, the process noise Q derived from the Jacobian, the measurement models of OptiTrack and the encoder, and the angle wrapping of the heading.
2. **Implementation.** We implemented the EKF in [`ekf_math.py`](localisation/ekf_math.py) (based on FilterPy) and the ROS 2 node [`localisation_node.py`](localisation/localisation_node.py) that runs it on the robot.
3. **First test with simulated data.** With [`simulate_and_plot.py`](localisation/simulate_and_plot.py) we checked the filter on a generated trajectory before using real data.
4. **Recording.** We drove the car in the model city and recorded ROS 2 bags for the three scenarios (static, straight, circle).
5. **Checking the raw data.** Before the evaluation we plotted the recorded data and checked it for OptiTrack dropouts and for the quality of the encoder ([`sensor_noise.py`](tools/sensor_noise.py), [`plot_bag_direct.py`](tools/plot_bag_direct.py)).
6. **Noise experiments.** We added noise to the recorded OptiTrack data, ran the filter and compared the result with the clean recording. Then we changed the process noise Q to see its effect ([`evaluate_ekf.py`](tools/evaluate_ekf.py)).
7. **Live demo.** We ran the node live on the car in the model city and showed all five states in a live plot ([`live_plot.py`](tools/live_plot.py)).

---

## Functional description

The full derivation is in the [design document](docs/Tracking_concept_using_Kalman_Filter_updated.pdf). This section gives a short summary.

### State

The filter estimates five state variables of the robot in the map frame:

| State | Unit | Measured by |
|-------|------|-------------|
| x, y (position) | m | OptiTrack |
| θ (heading) | rad | OptiTrack (quaternion converted to yaw) |
| v (forward velocity) | m/s | wheel encoder |
| ω (angular velocity) | rad/s | not measured, estimated by the filter |

### Algorithm

We use an **Extended Kalman Filter** because the motion model contains cos θ and sin θ and is therefore nonlinear. The motion model is **CTRV** (constant turn rate and velocity):

```math
x_k = x_{k-1} + v\cos\theta\,\Delta t,\quad
y_k = y_{k-1} + v\sin\theta\,\Delta t,\quad
\theta_k = \theta_{k-1} + \omega\,\Delta t,\quad
v_k = v_{k-1},\quad
\omega_k = \omega_{k-1}
```

The filter is **event driven**: every time a message arrives, it first predicts over the real time Δt since the last message, then corrects with the sensor that sent the message.

- **Prediction:** state with the motion model, covariance with `P = Φ P Φᵀ + Q`.
- **Process noise:** `Q = Φ · diag(0, 0, 0, σa², σα²) · Φᵀ · Δt`. σa is the random linear acceleration and σα the random angular acceleration. Q is recomputed at every step because it depends on Δt and on the heading.
- **Correction:** with the Kalman gain `K = P Hᵀ (H P Hᵀ + R)⁻¹`. Before the OptiTrack correction the measured yaw is shifted next to the predicted heading so that the jump at ±180° does not cause a wrong correction.

### Sensors and parameters

| Sensor | Measures | Rate | Measurement noise R |
|--------|----------|------|---------------------|
| OptiTrack | x, y, θ | 30 Hz | σx = σy = 0.02 m, σθ = 0.3 rad |
| Wheel encoder | v | 12 Hz | σv = 0.05 m/s |

| Parameter | Value in `ekf_math.py` |
|-----------|------------------------|
| σa (process noise, linear) | 0.2 m/s² |
| σα (process noise, angular) | 0.3 rad/s² |
| P₀ | diag(0.04², 0.04², 0.04², 0.4², 0.4²) |
| Start state | first OptiTrack pose, v = ω = 0 |

---

## Interface description

The node is `swachhbot_localisation` ([`localisation/localisation_node.py`](localisation/localisation_node.py)).

| Direction | Topic | Message type | Content |
|-----------|-------|--------------|---------|
| Input | `/pose_modelcars` | `mocap4r2_msgs/RigidBodies` | OptiTrack pose of all rigid bodies; the car is selected with the parameter `rigid_body_name` |
| Input | `/ackermann_drive_feedback` | `ackermann_msgs/AckermannDrive` | `speed` field used as measured velocity v |
| Output | `/localization/vehicle_state` | `nav_msgs/Odometry` | x, y, θ (as quaternion), v (`twist.linear.x`), ω (`twist.angular.z`) and covariances from P; 20 Hz |
| Output | `/tf` | `tf2_msgs/TFMessage` | transform `map` -> `base_link` from the same estimate (can be switched off with `publish_tf`) |

The component has one output topic, `/localization/vehicle_state`, which contains all five states. Other components (for example the controller) only need this topic.

| Parameter | Type | Default | Meaning |
|-----------|------|---------|---------|
| `rigid_body_name` | string | `"5"` | OptiTrack rigid body of the car to follow |
| `publish_tf` | bool | `true` | publish the `map` -> `base_link` transform |

Start the node:

```bash
ros2 run localisation localisation_node --ros-args -p rigid_body_name:="'5'"
```

The quotes around the name make ROS read it as a string; without them a name like `5` is read as a number.

The input and output plots of the node are the **states plots** in [Results](#results): the grey dots are the input (OptiTrack measurement), the black line is the reference and the red line is the output of the filter.

---

## Experiments

### Idea

OptiTrack is very accurate. When we measured a car that was standing still, the position changed by only about 0.01 mm and the heading by about 0.005°. So the clean OptiTrack recording can be used as **ground truth**. To test the filter we made the OptiTrack data worse on purpose by adding random noise, gave this noisy data to the filter, and compared the filter output with the clean recording. Since the noise is generated by us, we know exactly how much noise the filter had to remove.

### Data

We used recordings in which the encoder was recorded from the start and its speed matched the speed from OptiTrack within about 5 %.

| Scenario | Bag | Duration | What the car did |
|----------|-----|----------|------------------|
| Static | `static` | 48 s | standing still |
| Straight | `bag_straight` | 11 s | accelerates to about 1.2 m/s, drives about 7.5 m, stops |
| Circle | `bag_circle` | 54 s | two laps of the track at about 1.1 m/s |

The straight run is not perfectly straight: the heading slowly changes from −2° to −27°.

The ROS 2 bags themselves are not stored in this repository; the resulting plots are in [`docs/experiments/`](docs/experiments/).

### Procedure

For every bag the script [`tools/evaluate_ekf.py`](tools/evaluate_ekf.py) does the following:

1. Takes the clean OptiTrack x, y, θ as ground truth. ω is calculated from the change of the OptiTrack heading. As reference for v we use the recorded encoder speed.
2. Adds Gaussian noise to the OptiTrack data: **1 cm** on x and y, **0.02 rad (1.15°)** on θ. The encoder data is used as it was recorded (no extra noise).
3. Runs the same filter as in `ekf_math.py` on the noisy data.
4. Compares the filter output with the ground truth and saves the plots.

The added noise is the same in all experiments (same random seed). Only the filter settings change, so all experiments are compared on exactly the same data.

### The three experiments

To show the effect of the process noise we ran the filter with three different values of Q. The measurement noise R and the added noise stay the same in all three.

| Experiment | σa | σα | R (x, y / θ / v) | Meaning |
|------------|----|----|------------------|---------|
| Exp 1: low Q | 0.05 m/s² | 0.1 rad/s² | 0.02 m / 0.3 rad / 0.05 m/s | filter trusts its motion model more |
| Exp 2: medium Q | 0.2 m/s² | 0.3 rad/s² | same | values of `ekf_math.py` |
| Exp 3: high Q | 0.8 m/s² | 1.2 rad/s² | same | filter trusts the measurements more |

Q grows with σ².

**How Q and R act together.** The Kalman gain K decides how much the filter believes a measurement. A high Q makes the prediction uncertain, so K becomes large and the filter follows the measurements. A low Q makes the filter believe its own prediction. A large R has the opposite effect of a high Q: the filter believes the sensor less. In all experiments R stays fixed, so the differences between them come only from Q.

**What this means in practice.** In our experiments this showed up as follows:

| | Low Q (Exp 1) | High Q (Exp 3) |
|---|---------------|----------------|
| Filter believes | its own prediction ("the car keeps its speed and turn rate") | the new measurement |
| Car standing still | very smooth estimate, noise is filtered out (v within ±0.02 m/s) | estimate jumps with the noise (v ±0.15 m/s) |
| Car starts, brakes or turns | estimate reacts late (ω about 0.5 s behind, heading error up to ±15° in corners) | estimate follows the car quickly (heading error mostly within ±5°) |
| OptiTrack glitch | estimate jumps less, but needs longer to come back | estimate jumps more (v up to 3.5 m/s), but comes back quickly |

The easiest place to see this is the zoom panel (3 s window) at the bottom of the circle noise plots: with the low Q the red line runs up to about 3 cm next to the black ground truth and reaches the turning points late, with the high Q it stays almost on top of it.

So Q is the knob between "smooth but slow" and "fast but noisy". There is no single best value: it depends on whether the car mostly stands still or mostly drives.

R works the same way, only from the sensor side. We see its practical effect in the heading: in `ekf_math.py` the heading noise is set to σθ = 0.3 rad (17°), although the real heading noise is much smaller. Because of this large R, the filter almost ignores the measured heading and the heading error in the circle stays above the measurement noise for every Q (see [Circle](#circle)).

### How to read the plots

**Noise plot** (`noise.png`) - shows the error, i.e. the difference to the ground truth:

- grey dots: noisy OptiTrack measurement − ground truth (the noise we added)
- red line: filter estimate − ground truth (the error of the filter)
- black line at 0: the ground truth
- "std" in the legend: the typical size of the deviation. If the red std is smaller than the grey std, the filter removed noise.
- bottom panel: raw x values in a 3 s window.

**States plot** (`states.png`) - shows the actual values of all five states: black = ground truth, grey = noisy measurement, red = filter estimate.

**Path plot** (`path.png`) - the path of the car seen from above (x/y in m): grey dots = noisy OptiTrack measurement, black line = ground truth, red line = filter estimate. In the static scenario the ground truth is a single point, so it is hidden under the red line.

In the θ plots, vertical lines near ±180° are only the angle wrapping from +180° to −180°, not errors.

---

## Results

All plots are in [`docs/experiments/`](docs/experiments/), one folder per experiment and scenario (`ExpN_*/<scenario>/noise.png`, `states.png` and `path.png`). They are the `*_noise.png`, `*_states.png` and `*_path.png` outputs of the three runs in [How to reproduce](#how-to-reproduce-the-experiments).

### Overview

Standard deviation of the error (filter − ground truth). The added noise has about 1.00 cm on x and y and 1.15° on θ in every experiment. The values are read from the legends of the noise plots. Best value per row in bold.

| Scenario | State | Added noise | Exp 1: low Q | Exp 2: medium Q | Exp 3: high Q |
|----------|-------|-------------|--------------|-----------------|---------------|
| Static | x | 1.00 cm | **0.23 cm** | 0.26 cm | 0.38 cm |
| Static | y | 0.98 cm | **0.06 cm** | **0.06 cm** | **0.06 cm** |
| Static | θ | 1.15° | **0.32°** | 0.37° | 0.48° |
| Straight | x | 0.99 cm | 1.86 cm | 1.34 cm | **1.03 cm** |
| Straight | y | 0.97 cm | 0.77 cm | 0.49 cm | **0.48 cm** |
| Straight | θ | 1.14° | **0.80°** | 0.94° | 1.35° |
| Circle | x | 1.00 cm | 3.12 cm | 2.73 cm | **1.92 cm** |
| Circle | y | 0.98 cm | 1.77 cm | 1.33 cm | **0.89 cm** |
| Circle | θ | 1.16° | 5.31° | 3.56° | **2.30°** |

In short: when the car stands still, the low Q is best. When the car drives, the high Q is best for the position (in the straight run the heading is still best with the low Q). In the circle the heading stays worse than the measurement for all three values of Q.

### Static

| | Noise plot | States plot | Path plot |
|---|-----------|-------------|-----------|
| Exp 1: low Q | [noise](docs/experiments/Exp1_low_Q/static/noise.png) | [states](docs/experiments/Exp1_low_Q/static/states.png) | [path](docs/experiments/Exp1_low_Q/static/path.png) |
| Exp 2: medium Q | [noise](docs/experiments/Exp2_medium_Q/static/noise.png) | [states](docs/experiments/Exp2_medium_Q/static/states.png) | [path](docs/experiments/Exp2_medium_Q/static/path.png) |
| Exp 3: high Q | [noise](docs/experiments/Exp3_high_Q/static/noise.png) | [states](docs/experiments/Exp3_high_Q/static/states.png) | [path](docs/experiments/Exp3_high_Q/static/path.png) |

When the car stands still, the motion model ("no motion") is correct. The prediction hardly moves the estimate, and every OptiTrack update moves it only a little, so the noise is averaged out. In all three experiments the red line stays close to 0, while the grey dots scatter by ±2 cm.

- **y improves the most** (0.98 → 0.06 cm). The car points along x (θ ≈ 4.5°), so small errors in v only move the estimate along x, not along y.
- **The smaller Q, the smoother the estimate.** With the low Q, v stays within ±0.02 m/s and ω within ±0.01 rad/s. With the high Q the filter follows each noisy measurement more: v jumps by ±0.15 m/s and ω by ±0.06 rad/s, and x gets worse (0.23 → 0.38 cm).
- **Path plot:** the noisy measurements scatter over about ±2 cm, while the red estimate stays in a much smaller cluster around the true position. The long red stroke at the start is the filter converging from its first (noisy) OptiTrack pose. With the high Q the red cluster is spread more along x than with the low Q, which matches the x values above.

### Straight

| | Noise plot | States plot | Path plot |
|---|-----------|-------------|-----------|
| Exp 1: low Q | [noise](docs/experiments/Exp1_low_Q/straight/noise.png) | [states](docs/experiments/Exp1_low_Q/straight/states.png) | [path](docs/experiments/Exp1_low_Q/straight/path.png) |
| Exp 2: medium Q | [noise](docs/experiments/Exp2_medium_Q/straight/noise.png) | [states](docs/experiments/Exp2_medium_Q/straight/states.png) | [path](docs/experiments/Exp2_medium_Q/straight/path.png) |
| Exp 3: high Q | [noise](docs/experiments/Exp3_high_Q/straight/noise.png) | [states](docs/experiments/Exp3_high_Q/straight/states.png) | [path](docs/experiments/Exp3_high_Q/straight/path.png) |

The straight run shows the same pattern (see the overview table). With the low Q, v needs about 0.5 s to reach the speed after starting and stays too high for about 0.5 s after braking. This causes an error of about 6 cm in x at 9–10 s. With the high Q the position error is the smallest (x 1.03 cm, y 0.48 cm). The path plots show the slightly curved path of the car; at this scale the red estimate follows the black ground truth in all three experiments and the differences between the Q values are only visible in the noise plots.

At about 1.9–2.6 s OptiTrack briefly froze and then jumped (the spikes in the x error in all three noise plots). During this time the filter followed the frozen position and its speed estimate dropped, even though the encoder correctly showed that the car was still driving. After about 0.3 s the filter recovered.

### Circle

| | Noise plot | States plot | Path plot |
|---|-----------|-------------|-----------|
| Exp 1: low Q | [noise](docs/experiments/Exp1_low_Q/circle/noise.png) | [states](docs/experiments/Exp1_low_Q/circle/states.png) | [path](docs/experiments/Exp1_low_Q/circle/path.png) |
| Exp 2: medium Q | [noise](docs/experiments/Exp2_medium_Q/circle/noise.png) | [states](docs/experiments/Exp2_medium_Q/circle/states.png) | [path](docs/experiments/Exp2_medium_Q/circle/path.png) |
| Exp 3: high Q | [noise](docs/experiments/Exp3_high_Q/circle/noise.png) | [states](docs/experiments/Exp3_high_Q/circle/states.png) | [path](docs/experiments/Exp3_high_Q/circle/path.png) |

In the circle the car speeds up, slows down and turns, which the CTRV model cannot predict. Here the value of Q matters much more:

- **Exp 1 (low Q):** the filter believes that the car hardly changes its speed and turn rate. In the states plot, the red ω comes about 0.5 s later than the black ω at every turn, and the heading error swings by ±10–15° in each corner. The position error is the largest (x 3.12 cm, y 1.77 cm).
- **Exp 2 (medium Q):** the lag is smaller (ω about 0.3 s late, heading error ±5–10°).
- **Exp 3 (high Q):** the filter reacts fastest. ω follows the turns more closely, and the position error is the smallest (x 1.92 cm, y 0.89 cm). y is now even below the added noise.

**Heading.** In all three experiments the heading error in the circle is larger than the noise of the measurement (best: 2.30° against 1.15°). The reason is the measurement noise σθ = 0.3 rad (17°) in `ekf_math.py`, which is much larger than the real heading noise. With this value the filter hardly uses the measured heading, so θ mostly comes from the prediction θ += ω·Δt, and ω is not measured. A larger Q makes ω react faster and reduces the lag, but it cannot replace the heading measurement.

**OptiTrack glitches.** At about 21.5 s, 24 s, 43.5 s and 46 s the ground truth itself has small jumps (visible as steps in the black x line). There OptiTrack lost the car for a moment. These moments cause the large spikes in all noise plots and make the std values bigger. With the high Q the filter recovers faster from them, but it also follows them more strongly (v spikes up to 3.5 m/s).

**Path plots.** The path plots show the two laps of the track. The red estimate follows the black ground truth in all three experiments; as in the straight run, the differences between the Q values are not visible at this scale but in the noise and states plots.

**Noise plots of the circle (error to ground truth; grey = added noise, red = filter):**

*Exp 1 (low Q)*

![Circle noise plot, Exp 1 (low Q)](docs/experiments/Exp1_low_Q/circle/noise.png)

*Exp 2 (medium Q)*

![Circle noise plot, Exp 2 (medium Q)](docs/experiments/Exp2_medium_Q/circle/noise.png)

*Exp 3 (high Q)*

![Circle noise plot, Exp 3 (high Q)](docs/experiments/Exp3_high_Q/circle/noise.png)

---

## Live demo in the model city

For the demo the node runs live on the car in the model city and all five estimated states are shown in a live plot.

**Before starting**

- The car is placed in the OptiTrack area and its rigid body is visible in Motive (in our tests car 5, rigid body `5`).
- The car driver is running, so that the encoder topic is published.
- In every terminal the ROS 2 workspace is sourced and the same domain is set:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=5
```

**1. Check that both sensors arrive**

```bash
ros2 topic hz /pose_modelcars              # about 30 Hz
ros2 topic hz /ackermann_drive_feedback    # about 12 Hz
```

**2. Start the filter** (terminal 1)

```bash
ros2 run localisation localisation_node --ros-args -p rigid_body_name:="'5'"
```

**3. Check the output** (terminal 2)

```bash
ros2 topic echo /localization/vehicle_state
```

**4. Start the live plot** (terminal 3)

```bash
python3 tools/live_plot.py --ros-args -p rigid_body_name:="'5'"
```

On the left the plot shows the path of the car from above, on the right x, y, θ, v and ω over the last 30 s. Black is OptiTrack, red is the filter, and the grey dots in the v plot are the encoder. The plot is updated every 0.2 s. The title shows the live numbers and the position difference between EKF and OptiTrack, and warns if the EKF output stops. When the window is closed the plot is saved as `live_plot.png`. For another car, change `rigid_body_name` in both the node and the plot.

**5. Drive the car** - first let it stand still, then drive straight and then a circle, so that all three scenarios are shown. When the car stands still, v and ω of the filter should be close to 0; while driving, the red path should lie on the black OptiTrack path.

---

## Main conclusions

1. **The filter works.** It estimates all five states from OptiTrack and the encoder. When the car stands still it removes most of the added noise in every setting (x from 1.00 cm to 0.23–0.38 cm, y to 0.06 cm).
2. **The process noise Q is a trade-off between a smooth and a fast estimate.** A low Q gives the smoothest estimate when the car stands still, but the filter lags behind real changes of speed and direction. A high Q follows the motion best (circle position 1.92 / 0.89 cm), but lets more noise through when the car stands still. For a driving robot a higher Q is the better choice; the medium Q (the value in `ekf_math.py`) is a compromise between both cases.
3. **The heading is limited by the measurement noise of θ, not by Q.** With σθ = 0.3 rad the filter hardly uses the measured heading, so the heading error in the circle stays above the measurement noise for every Q. A smaller σθ (closer to the real noise) is the next step.
4. **The filter follows OptiTrack also when OptiTrack is wrong.** Short dropouts and jumps of OptiTrack go directly into the estimate. Most of the large errors in the circle come from these moments.

---

## Limitations and next steps

- **Heading noise σθ:** reduce from 0.3 rad to about 0.02–0.05 rad and repeat the evaluation.
- **Outlier rejection:** ignore OptiTrack poses that repeat exactly or jump too far (innovation gating), so that the encoder can carry the estimate through a dropout.
- **ω from the steering angle:** ω is not measured. It could be calculated from the steering angle (ω = v · tan δ / L), which would reduce the lag in turns.
- **Encoder of car 5:** its speed is about 30 % too high (scale about 0.72) and it reacts before the car moves (wheel slip). The recordings used for the experiments do not have this problem (encoder speed within about 5 % of OptiTrack).
- **Ground truth:** OptiTrack itself has short glitches at some places of the track, so part of the error in the circle comes from the reference and not from the filter.
- **Publish timer:** publishing directly after each update would remove the delay of up to 50 ms.

---

## Tools and how to reproduce

The folder [`tools/`](tools/) contains the scripts for the evaluation, the noise analysis and the live demo.

| Script | Purpose | Needs |
|--------|---------|-------|
| [`tools/evaluate_ekf.py`](tools/evaluate_ekf.py) | adds noise, runs the filter, saves plots and tables (offline evaluation) | numpy, matplotlib, ROS sourced (reads the bag folders) |
| [`tools/sensor_noise.py`](tools/sensor_noise.py) | checks the raw data (dropouts, real OptiTrack noise, encoder scale) | numpy only (reads the `.db3` file directly) |
| [`tools/plot_bag_direct.py`](tools/plot_bag_direct.py) | plots the raw data of a bag | numpy, matplotlib, ROS sourced |
| [`tools/live_plot.py`](tools/live_plot.py) | live plot of OptiTrack against the filter (live demo) | numpy, matplotlib, ROS sourced |

numpy and matplotlib are installed with `poetry install --with dev` (see [Installation and running](#installation-and-running)).

Check the raw data of a bag:

```bash
python3 tools/sensor_noise.py ~/bags/static --body <rigid_body_name> --window 0:60
python3 tools/plot_bag_direct.py ~/bags/bag_circle --body <rigid_body_name> --show
```

### How to reproduce the experiments

Run from the folder that contains the bags (`static`, `bag_straight`, `bag_circle`). Set `TOOLS` to the `tools` folder of this repository first:

```bash
source /opt/ros/humble/setup.bash
TOOLS=<path-to-this-repository>/tools
BODY=<rigid_body_name>      # OptiTrack rigid body of the recorded car

# Exp 1: low Q
python3 $TOOLS/evaluate_ekf.py static bag_straight bag_circle --body $BODY --window static=0:60 \
    --sigma-opt-xy 0.01 --sigma-opt-theta 0.02 --sigma-enc 0 \
    --v-reference encoder --q-model node \
    --sigma-a 0.05 --sigma-alpha 0.1 --r-xy 0.02 --r-theta 0.3 --r-v 0.05 \
    --label "Exp 1 (low Q)" --out exp1_low_q

# Exp 2: medium Q
python3 $TOOLS/evaluate_ekf.py static bag_straight bag_circle --body $BODY --window static=0:60 \
    --sigma-opt-xy 0.01 --sigma-opt-theta 0.02 --sigma-enc 0 \
    --v-reference encoder --q-model node \
    --sigma-a 0.2 --sigma-alpha 0.3 --r-xy 0.02 --r-theta 0.3 --r-v 0.05 \
    --label "Exp 2 (medium Q)" --out exp2_medium_q

# Exp 3: high Q
python3 $TOOLS/evaluate_ekf.py static bag_straight bag_circle --body $BODY --window static=0:60 \
    --sigma-opt-xy 0.01 --sigma-opt-theta 0.02 --sigma-enc 0 \
    --v-reference encoder --q-model node \
    --sigma-a 0.8 --sigma-alpha 1.2 --r-xy 0.02 --r-theta 0.3 --r-v 0.05 \
    --label "Exp 3 (high Q)" --out exp3_high_q
```

What the options mean:

| Option | Meaning |
|--------|---------|
| `--body $BODY` | OptiTrack rigid body of the recorded car |
| `--window static=0:60` | use only 0–60 s of the `static` bag |
| `--sigma-opt-xy`, `--sigma-opt-theta`, `--sigma-enc` | noise that is **added** to the recording (x, y in m; θ in rad; encoder in m/s, 0 = no extra noise) |
| `--v-reference encoder` | reference for v is the recorded encoder speed |
| `--q-model node` | build Q exactly like `ekf_math.py` (`Φ · diag(0, 0, 0, σa², σα²) · Φᵀ · Δt`) |
| `--sigma-a`, `--sigma-alpha` | process noise of the filter (σa, σα) |
| `--r-xy`, `--r-theta`, `--r-v` | measurement noise R that the **filter assumes** |
| `--label`, `--out` | title in the plots and output folder |

> **Note:** the default values of `evaluate_ekf.py` (σa = 0.1, σα = 0.5, ...) are *not* the values of `ekf_math.py`. Always pass the parameters explicitly as shown above to reproduce Exp 1-3.

Each run writes, per bag, `<bag>_noise.png`, `<bag>_states.png`, `<bag>_path.png`, `<bag>_errors.png`, Q/R sweep plots (`<bag>_q_effect.png`, `<bag>_r_effect.png`) and the tables `results.md` / `results.csv`. The plots in [`docs/experiments/`](docs/experiments/) are the noise, states and path plots of the three runs.

---

## Installation and running

### Prerequisites

- ROS 2 Humble
- Python 3.10
- Poetry

This project uses **Poetry** for dependency management, so the development environment is reproducible on different systems.

### Installation

Clone the repository into your ROS 2 workspace:

```bash
git clone https://gitlab.hs-coburg.de/swachhbot/swachhbot_localization
```

Install the project dependencies (with the development tools, e.g. matplotlib for the scripts in `tools/`):

```bash
poetry install --with dev
```

Activate the Poetry virtual environment:

```bash
source .venv/bin/activate
```

### Running the localization node

```bash
ros2 run localisation localisation_node --ros-args -p rigid_body_name:="'5'"
```

The offline simulation with generated data (step 3 in [How we worked](#how-we-worked)) is started from the package folder:

```bash
cd localisation
python3 simulate_and_plot.py
```

---

## Testing and CI

Run the complete test suite using:

```bash
poetry run pytest
```

The test suite includes:

- Unit tests of the node ([`test/test_localisation.py`](test/test_localisation.py))
- flake8 checks
- pep257 documentation checks
- Copyright checks

The GitLab pipeline ([`.gitlab-ci.yml`](.gitlab-ci.yml), image `ros:humble`) runs two stages:

- **linting:** `pre-commit` with isort, ruff and mypy over all Python files (this includes `tools/`)
- **component-test:** the node tests with coverage

---

## Project layout

```text
swachhbot_localization/
├── localisation/                 # ROS 2 package source
│   ├── __init__.py
│   ├── ekf_math.py               # EKF: CTRV model, Q, R, correction steps
│   ├── localisation_node.py      # ROS 2 node (inputs, EKF, outputs)
│   └── simulate_and_plot.py      # offline EKF test with generated data
├── tools/                        # evaluation, noise analysis, live demo
│   ├── evaluate_ekf.py
│   ├── sensor_noise.py
│   ├── plot_bag_direct.py
│   └── live_plot.py
├── docs/
│   ├── Tracking_concept_using_Kalman_Filter_updated.pdf   # design document
│   └── experiments/              # result plots: ExpN_*/<scenario>/{noise,states,path}.png
├── test/                         # unit tests and linter tests
├── resource/                     # ROS 2 package resources
├── pyproject.toml                # Poetry configuration
├── poetry.lock                   # locked dependencies
├── package.xml                   # ROS 2 package manifest
├── setup.py, setup.cfg           # package setup
├── .pre-commit-config.yaml       # isort, ruff, mypy
└── .gitlab-ci.yml                # GitLab CI pipeline
```

---

## References, AI usage and license

**Responsible**

- Tracking (M4-US2): Purav Panchal, Sai Ganesh Sudigali
- Package setup and CI: Prajeeth Gunasekaran (maintainer in `package.xml`)

**References**

- M. S. Grewal and A. P. Andrews, *Kalman Filtering: Theory and Practice Using MATLAB*, 2nd ed., Wiley, 2001.
- R. R. Labbe, FilterPy, <https://github.com/rlabbe/filterpy>
- Sensor Data Fusion lecture notes.

**AI usage**

AI tools were used for help with writing the evaluation scripts, explaining results and improving the wording of this documentation.

**License**

This project is developed as part of the **SwachhBot academic project**. Refer to the associated course or project documentation for licensing information.
