"""Stage 1 - Simulation of the Swachh Bot EKF (Section 6 of the report).

1. Generate a ground-truth path with straight sections and 90 deg turns.
2. Create noisy sensor data from it: OptiTrack (x, y, quaternion) at 120 Hz,
   wheel-encoder velocity at 50 Hz, with the noise R_OptiTrack and R_Encoder.
3. Merge both sensors in time order and run the EKF.
4. Compare the estimate with the ground truth: RMSE and error vs. +-3 sigma.
"""
import matplotlib.pyplot as plt
import numpy as np
from ekf_math import (ENC_RATE, OPTI_RATE, r_encoder, r_optitrack, run_filter,
                      wrap)

rng = np.random.default_rng(42)          # fixed seed: same result every run

# ---------------------------------------------------------------
# 1. Ground truth
# ---------------------------------------------------------------
SIM_RATE = 600.0                         # 600 Hz: both 120 Hz and 50 Hz fit exactly
DT = 1.0 / SIM_RATE
V_CRUISE = 0.3                           # m/s   driving speed
W_TURN = 0.5                             # rad/s turning rate in a 90 deg turn
T_TURN = (np.pi / 2) / W_TURN            # s     duration of one 90 deg turn

# Route: (duration in s, commanded v, commanded omega)
# A closed loop: straight - left turn - straight - left turn ...
route = []
for straight_length in [2.0, 1.5, 2.0, 1.5]:
    route.append((straight_length / V_CRUISE, V_CRUISE, 0.0))   # straight
    route.append((T_TURN, V_CRUISE, W_TURN))                    # 90 deg left turn
route.append((2.0, 0.0, 0.0))                                   # stop at the end

# Start point and heading (robot at rest, facing -x like the START POINT in the map)
x, y, theta, v, w = 3.0, 0.5, np.pi, 0.0, 0.0

truth_rows = []                               # rows: t, x, y, theta, v, omega
t = 0.0
for duration, v_cmd, w_cmd in route:
    for _ in range(int(round(duration * SIM_RATE))):
        # Small random accelerations around the commanded motion
        a = 2.0 * (v_cmd - v) + rng.normal(0, 0.05)       # m/s^2
        alpha = 4.0 * (w_cmd - w) + rng.normal(0, 0.10)   # rad/s^2
        v = max(v + a * DT, 0.0)
        w = w + alpha * DT
        # Move with the same CTRV equations as the motion model
        x += v * np.cos(theta) * DT
        y += v * np.sin(theta) * DT
        theta = wrap(theta + w * DT)
        t += DT
        truth_rows.append((t, x, y, theta, v, w))

truth = np.array(truth_rows)
n_steps = len(truth)

# ---------------------------------------------------------------
# 2. Noisy sensor data
# ---------------------------------------------------------------
sig_x, sig_y, sig_th = np.sqrt(np.diag(r_optitrack))
sig_v = np.sqrt(r_encoder[0, 0])
opti_every = int(SIM_RATE / OPTI_RATE)   # every 5th step  -> 120 Hz
enc_every = int(SIM_RATE / ENC_RATE)     # every 12th step -> 50 Hz

measurements = []
for i in range(n_steps):
    t_i, x_i, y_i, th_i, v_i, _omega_i = truth[i]
    if i % opti_every == 0:
        x_m = x_i + rng.normal(0, sig_x)
        y_m = y_i + rng.normal(0, sig_y)
        yaw_m = th_i + rng.normal(0, sig_th)
        q = (0.0, 0.0, np.sin(yaw_m / 2), np.cos(yaw_m / 2))   # yaw -> quaternion
        measurements.append((t_i, "optitrack", (x_m, y_m, *q)))
    if i % enc_every == 0:
        measurements.append((t_i, "encoder", v_i + rng.normal(0, sig_v)))

measurements.sort(key=lambda m: m[0])    # merge both sensors in time order

# ---------------------------------------------------------------
# 3. Run the filter
# ---------------------------------------------------------------
times, est, var = run_filter(measurements)

# Ground truth at the same times as the estimates
idx = np.round(times * SIM_RATE).astype(int) - 1
true_at = truth[idx, 1:]                 # x, y, theta, v, omega

err = est - true_at
err[:, 2] = wrap(err[:, 2])              # heading error the short way round
sigma = np.sqrt(var)

# ---------------------------------------------------------------
# 4. Evaluation
# ---------------------------------------------------------------
names = ["x [m]", "y [m]", "theta [rad]", "v [m/s]", "omega [rad/s]"]
rmse = np.sqrt(np.mean(err**2, axis=0))
inside = np.mean(np.abs(err) <= 3 * sigma, axis=0) * 100

opti = np.array([m[2][:2] for m in measurements if m[1] == "optitrack"])
opti_t = np.array([m[0] for m in measurements if m[1] == "optitrack"])
opti_idx = np.round(opti_t * SIM_RATE).astype(int) - 1
rmse_opti = np.sqrt(np.mean((opti - truth[opti_idx, 1:3])**2, axis=0))

print(f"Simulated {truth[-1, 0]:.1f} s, {len(measurements)} measurements")
print(f"{'State':<15}{'RMSE':>12}{'inside 3 sigma':>17}")
for n, r, p in zip(names, rmse, inside):
    print(f"{n:<15}{r:>12.5f}{p:>16.1f}%")
print(f"\nRaw OptiTrack RMSE: x = {rmse_opti[0]:.5f} m, y = {rmse_opti[1]:.5f} m")

# Plot 1: path
fig, ax = plt.subplots(figsize=(7, 6))
ax.plot(opti[:, 0], opti[:, 1], ".", ms=1.5, color="0.7", label="OptiTrack (noisy)")
ax.plot(truth[:, 1], truth[:, 2], "-", lw=2, color="black", label="Ground truth")
ax.plot(est[:, 0], est[:, 1], "--", lw=1.5, color="tab:blue", label="EKF estimate")
ax.plot(truth[0, 1], truth[0, 2], "o", color="tab:green", label="Start")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.set_title("Simulated path in the map frame")
ax.axis("equal")
ax.grid(alpha=0.3)
ax.legend()
fig.tight_layout()
fig.savefig("sim_path.png", dpi=150)

# Plot 2: estimation error with +-3 sigma bounds
fig, axes = plt.subplots(5, 1, figsize=(9, 11), sharex=True)
for k, ax in enumerate(axes):
    ax.plot(times, err[:, k], color="tab:blue", lw=0.8, label="Error (estimate - truth)")
    ax.plot(times, 3 * sigma[:, k], color="tab:red", lw=0.8, ls="--", label="+-3 sigma")
    ax.plot(times, -3 * sigma[:, k], color="tab:red", lw=0.8, ls="--")
    ax.set_ylabel(names[k])
    ax.grid(alpha=0.3)
    lim = 4 * np.percentile(3 * sigma[:, k], 50)
    ax.set_ylim(-lim, lim)
axes[0].legend(loc="upper right")
axes[0].set_title("Estimation error and +-3 sigma bounds from P")
axes[-1].set_xlabel("time [s]")
fig.tight_layout()
fig.savefig("sim_errors.png", dpi=150)

# Plot 3: velocities (not measured directly: omega has no sensor)
fig, axes = plt.subplots(2, 1, figsize=(9, 5), sharex=True)
axes[0].plot(truth[:, 0], truth[:, 4], color="black", lw=2, label="Ground truth")
axes[0].plot(times, est[:, 3], "--", color="tab:blue", label="EKF estimate")
axes[0].set_ylabel("v [m/s]")
axes[0].legend()
axes[1].plot(truth[:, 0], truth[:, 5], color="black", lw=2)
axes[1].plot(times, est[:, 4], "--", color="tab:blue")
axes[1].set_ylabel("omega [rad/s]")
axes[1].set_xlabel("time [s]")
for ax in axes:
    ax.grid(alpha=0.3)
axes[0].set_title("Linear and angular velocity")
fig.tight_layout()
fig.savefig("sim_velocity.png", dpi=150)

print("\nSaved: sim_path.png, sim_errors.png, sim_velocity.png")
plt.show()
