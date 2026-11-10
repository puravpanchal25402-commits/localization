#!/usr/bin/env python3
"""
Offline EKF evaluation on recorded ROS 2 bag data + generated noise.

Criterion 5: "The performance of the algorithm is evaluated using simulated
data (allowed: optitrack + generated noise). The effects of changing the
process and measurement noise are demonstrated."

Input:  per scenario EITHER the bag folder itself (needs ROS sourced)
        OR the CSV files written by bag_to_csv.py:
        <prefix>_pose.csv     columns: t, name, x, y, z, yaw
        <prefix>_encoder.csv  columns: t, topic, speed, steering_angle

What it does for every scenario:
  1. Ground truth   = clean OptiTrack pose (x, y, theta); v and omega are
                      derived from it by differentiation + smoothing.
  2. Measurements   = ground truth pose + Gaussian noise, encoder speed from
                      the bag + Gaussian noise.
  3. EKF            = same model as ekf_math.py (state [x, y, theta, v, omega],
                      motion model x += v cos(theta) dt, ...).
  4. Experiments    = nominal run, process-noise (Q) sweep, measurement-noise
                      (R) sweep, injected-noise-level sweep. Each setting is
                      repeated with several random seeds (Monte Carlo) and
                      the RMSE is averaged.
  5. Output         = plots per scenario + results.md / results.csv tables.

Usage:
  source /opt/ros/humble/setup.bash
  python3 evaluate_ekf.py ~/bags/bag_static ~/bags/bag_straight \
      ~/bags/bag_circle --body <rigid_body_name> --window bag_static=0:60 --out results
"""

import argparse
import csv
import math
import os
from collections import defaultdict

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# ----------------------------------------------------------------------------
# Nominal filter parameters (same values as ekf_math.py)
# ----------------------------------------------------------------------------
SIGMA_A = 0.1          # m/s^2   random linear acceleration
SIGMA_ALPHA = 0.5      # rad/s^2 random angular acceleration
SIGMA_OPT = np.array([0.01, 0.01, 0.02])   # OptiTrack x [m], y [m], theta [rad]
SIGMA_ENC = 0.02       # encoder speed [m/s]
P0 = np.diag([0.04**2, 0.04**2, 0.04**2, 0.4**2, 0.4**2])
WHEELBASE = 0.26       # m, only used with --encoder v_omega

# Sweep factors (multiply the standard deviations)
Q_FACTORS = [0.1, 0.3, 1.0, 3.0, 10.0]
R_FACTORS = [0.1, 0.3, 1.0, 3.0, 10.0]
NOISE_FACTORS = [0.5, 1.0, 2.0, 4.0]

TAG = ""   # settings shown in every plot title, set in main()
Q_MODEL = "discrete"   # "node" = Q exactly as in ekf_math.py
R_FILTER = None        # (r_xy, r_theta, r_v): R the filter assumes; None = same as added noise

STATE_NAMES = ["x [m]", "y [m]", "theta [deg]", "v [m/s]", "omega [rad/s]"]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ----------------------------------------------------------------------------
# Data loading
# ----------------------------------------------------------------------------
def read_bag_folder(bag, enc_topic):
    """
    Read a ROS 2 bag folder directly (needs ROS sourced).

    Returns pose rows per rigid body [(t, x, y, yaw)] and encoder rows
    per topic [(t, speed, steering)], t = record time in seconds.
    """
    try:
        from rclpy.serialization import deserialize_message
        from rosbag2_py import (ConverterOptions, SequentialReader,
                                StorageOptions)
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        raise SystemExit("Reading a bag folder needs ROS sourced:\n"
                         "  source /opt/ros/humble/setup.bash")
    storage = "sqlite3"
    with open(os.path.join(bag, "metadata.yaml")) as f:
        for line in f:
            if "storage_identifier:" in line:
                storage = line.split(":", 1)[1].strip()
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag, storage_id=storage),
                ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes = {t: get_message(types[t]) for t in types
               if t == "/pose_modelcars" or "ackermann" in t}
    pose_rows, enc_rows = defaultdict(list), defaultdict(list)
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in classes:
            continue
        msg = deserialize_message(data, classes[topic])
        t = t_ns * 1e-9
        if topic == "/pose_modelcars":
            for rb in msg.rigidbodies:
                p, q = rb.pose.position, rb.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y ** 2 + q.z ** 2))
                pose_rows[rb.rigid_body_name].append((t, p.x, p.y, yaw))
        else:
            enc_rows[topic].append((t, msg.speed, msg.steering_angle))
    return pose_rows, enc_rows


def load_scenario(prefix, body, enc_topic, yaw_offset, window=None):
    if os.path.isdir(prefix) and os.path.exists(
            os.path.join(prefix, "metadata.yaml")):
        pose_rows, enc_rows = read_bag_folder(prefix, enc_topic)
    else:
        pose_rows, enc_rows = defaultdict(list), defaultdict(list)
        with open(prefix + "_pose.csv") as f:
            for r in csv.DictReader(f):
                pose_rows[r["name"]].append(
                    (float(r["t"]), float(r["x"]), float(r["y"]),
                     float(r["yaw"])))
        with open(prefix + "_encoder.csv") as f:
            for r in csv.DictReader(f):
                enc_rows[r["topic"]].append(
                    (float(r["t"]), float(r["speed"]),
                     float(r["steering_angle"])))
    if body is None:
        if len(pose_rows) != 1:
            raise SystemExit(
                f"{prefix}: several rigid bodies found {sorted(pose_rows)}; "
                "choose one with --body")
        body = next(iter(pose_rows))
    if body not in pose_rows:
        raise SystemExit(f"{prefix}: rigid body '{body}' not found, "
                         f"available: {sorted(pose_rows)}")
    pose = np.array(sorted(pose_rows[body]))

    if not enc_rows.get(enc_topic):
        print(f"\n   WARNING {prefix}: no messages on {enc_topic} - running this "
              "bag with OptiTrack only (no encoder update)")
        enc = np.zeros((0, 3))
    else:
        enc = np.array(sorted(enc_rows[enc_topic]))

    # time from the start of the recording (same zero as plot_bag_direct.py)
    t0 = min(pose[0, 0], enc[0, 0]) if len(enc) else pose[0, 0]
    pose[:, 0] -= t0
    enc[:, 0] -= t0
    if window is not None:
        a, b = window
        pose = pose[(pose[:, 0] >= a) & (pose[:, 0] <= b)]
        enc = enc[(enc[:, 0] >= a) & (enc[:, 0] <= b)]
        if len(pose) < 10:
            raise SystemExit(f"{prefix}: too little data in window {a}-{b} s")
    pose[:, 3] = wrap(pose[:, 3] - yaw_offset)
    return pose, enc, body


def smooth(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    pad = n // 2
    xp = np.pad(x, (pad, n - 1 - pad), mode="edge")
    return np.convolve(xp, k, mode="valid")


def ground_truth(pose, window_s=0.3):
    """Clean OptiTrack pose -> [t, x, y, theta, v, omega]."""
    t, x, y, th = pose.T
    rate = (len(t) - 1) / (t[-1] - t[0])
    n = max(1, int(round(window_s * rate)))
    xs, ys = smooth(x, n), smooth(y, n)
    th_u = smooth(np.unwrap(th), n)
    dx, dy, dth = np.gradient(xs, t), np.gradient(ys, t), np.gradient(th_u, t)
    v = dx * np.cos(th) + dy * np.sin(th)       # signed forward speed
    return np.column_stack([t, x, y, th, smooth(v, n), smooth(dth, n)])


def estimate_yaw_offset(pose, min_step=0.02):
    """Heading reported by OptiTrack minus direction of travel (moving parts)."""
    t, x, y, th = pose.T
    # use displacement over ~0.2 s to reduce noise
    k = max(1, int(0.2 * (len(t) - 1) / (t[-1] - t[0])))
    dx, dy = x[k:] - x[:-k], y[k:] - y[:-k]
    moving = np.hypot(dx, dy) > min_step
    if moving.sum() < 5:
        return None
    diff = wrap(th[:-k][moving] - np.arctan2(dy[moving], dx[moving]))
    return math.atan2(np.sin(diff).mean(), np.cos(diff).mean())


# ----------------------------------------------------------------------------
# EKF (same model as ekf_math.py)
# ----------------------------------------------------------------------------
class EKF:
    def __init__(self, x0, P0, sigma_a, sigma_alpha):
        self.x = x0.astype(float).copy()
        self.P = P0.copy()
        self.qa2 = sigma_a ** 2
        self.qw2 = sigma_alpha ** 2

    def predict(self, dt):
        if dt <= 0:
            return
        x, y, th, v, w = self.x
        c, s = math.cos(th), math.sin(th)
        self.x = np.array([x + v * c * dt, y + v * s * dt,
                           wrap(th + w * dt), v, w])
        F = np.eye(5)
        F[0, 2], F[0, 3] = -v * s * dt, c * dt
        F[1, 2], F[1, 3] = v * c * dt, s * dt
        F[2, 4] = dt
        G = np.array([[0.5 * dt**2 * c, 0], [0.5 * dt**2 * s, 0],
                      [0, 0.5 * dt**2], [dt, 0], [0, dt]])
        if Q_MODEL == "node":
            # ekf_math.process_noise_covariance: Q = Phi * diag(0,0,0,sa^2,sw^2) * Phi^T * dt
            Q = F @ np.diag([0, 0, 0, self.qa2, self.qw2]) @ F.T * dt
        else:
            Q = G @ np.diag([self.qa2, self.qw2]) @ G.T
        self.P = F @ self.P @ F.T + Q

    def update(self, z, H, R, angle_rows=()):
        innov = z - H @ self.x
        for i in angle_rows:
            innov[i] = wrap(innov[i])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innov
        self.x[2] = wrap(self.x[2])
        I_KH = np.eye(5) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T   # Joseph form


H_OPT = np.array([[1, 0, 0, 0, 0], [0, 1, 0, 0, 0], [0, 0, 1, 0, 0]], float)
H_ENC_V = np.array([[0, 0, 0, 1, 0]], float)
H_ENC_VW = np.array([[0, 0, 0, 1, 0], [0, 0, 0, 0, 1]], float)


def make_measurements(pose, enc, noise_factor, rng):
    """Add Gaussian noise to the recorded sensor data."""
    opt = pose.copy()
    opt[:, 1:4] += rng.normal(0, 1, (len(pose), 3)) * SIGMA_OPT * noise_factor
    opt[:, 3] = wrap(opt[:, 3])
    e = enc.copy()
    e[:, 1] += rng.normal(0, SIGMA_ENC * noise_factor, len(enc))
    return opt, e


def run_ekf(opt, enc, q_factor=1.0, r_factor=1.0, noise_factor=1.0,
            encoder_mode="v"):
    """
    Run the EKF over the time-sorted measurements.

    Returns the estimate and covariance diagonal at every OptiTrack time stamp
    (after the update), so it can be compared with the ground truth.
    r_factor scales the R the filter *assumes*; the injected noise is set by
    make_measurements. Matched R uses noise_factor * r_factor.
    """
    r_base = (np.array([R_FILTER[0], R_FILTER[0], R_FILTER[1]]) if R_FILTER
              else SIGMA_OPT * noise_factor)
    r_v = R_FILTER[2] if R_FILTER else SIGMA_ENC * noise_factor
    R_opt = np.diag((r_base * r_factor) ** 2)
    if encoder_mode == "v":
        H_enc = H_ENC_V
        R_enc = np.diag([(r_v * r_factor) ** 2])
    else:
        H_enc = H_ENC_VW
        sw = SIGMA_ENC / WHEELBASE * 2
        R_enc = np.diag([(SIGMA_ENC * noise_factor * r_factor) ** 2,
                         (sw * noise_factor * r_factor) ** 2])

    events = [(t, 0, i) for i, t in enumerate(opt[:, 0])] + \
             [(t, 1, i) for i, t in enumerate(enc[:, 0])]
    events.sort()

    first = opt[0]
    ekf = EKF(np.array([first[1], first[2], first[3], 0.0, 0.0]), P0,
              SIGMA_A * q_factor, SIGMA_ALPHA * q_factor)
    t_prev = first[0]
    est = np.full((len(opt), 5), np.nan)
    var = np.full((len(opt), 5), np.nan)
    started = False
    for t, kind, i in events:
        if not started:
            if kind == 0 and i == 0:
                started = True
                est[0], var[0] = ekf.x, np.diag(ekf.P)
            continue
        ekf.predict(t - t_prev)
        t_prev = t
        if kind == 0:
            ekf.update(opt[i, 1:4], H_OPT, R_opt, angle_rows=(2,))
            est[i], var[i] = ekf.x, np.diag(ekf.P)
        else:
            v_meas = enc[i, 1]
            if encoder_mode == "v":
                z = np.array([v_meas])
            else:
                z = np.array([v_meas,
                              v_meas * math.tan(enc[i, 2]) / WHEELBASE])
            ekf.update(z, H_enc, R_enc)
    return est, var


def errors(est, gt):
    e = est - gt[:, 1:6]
    e[:, 2] = wrap(e[:, 2])
    return e


def rmse(est, gt, skip_s=1.0):
    """RMSE per state, ignoring the first second (filter convergence)."""
    m = gt[:, 0] >= gt[0, 0] + skip_s
    e = errors(est, gt)[m]
    r = np.sqrt(np.nanmean(e ** 2, axis=0))
    pos = math.sqrt(r[0] ** 2 + r[1] ** 2)
    return {"pos_m": pos, "x_m": r[0], "y_m": r[1],
            "theta_deg": math.degrees(r[2]), "v_ms": r[3], "omega_rads": r[4]}


def monte_carlo(pose, enc, gt, runs, seed, **kw):
    noise_factor = kw.get("noise_factor", 1.0)
    out = []
    for k in range(runs):
        rng = np.random.default_rng(seed + k)
        opt, e = make_measurements(pose, enc, noise_factor, rng)
        est, _ = run_ekf(opt, e, **kw)
        out.append(rmse(est, gt))
    return {key: float(np.mean([o[key] for o in out])) for key in out[0]}


def meas_rmse(pose, gt, runs, seed, noise_factor=1.0):
    """RMSE of the raw noisy OptiTrack measurement, as a reference."""
    vals = []
    for k in range(runs):
        rng = np.random.default_rng(seed + k)
        opt, _ = make_measurements(pose, pose[:1, :3], noise_factor, rng)
        e = opt[:, 1:4] - gt[:, 1:4]
        e[:, 2] = wrap(e[:, 2])
        r = np.sqrt(np.mean(e ** 2, axis=0))
        vals.append((math.hypot(r[0], r[1]), math.degrees(r[2])))
    v = np.mean(vals, axis=0)
    return {"pos_m": v[0], "theta_deg": v[1]}


# ----------------------------------------------------------------------------
# Plots
# ----------------------------------------------------------------------------
def deg_if(i, a):
    return np.degrees(a) if i == 2 else a


def plot_path(name, gt, opt, est, out):
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.plot(opt[:, 1], opt[:, 2], ".", ms=2, color="0.7",
            label="noisy OptiTrack")
    ax.plot(gt[:, 1], gt[:, 2], "k-", lw=2, label="ground truth")
    ax.plot(est[:, 0], est[:, 1], "-", color="tab:red", lw=1.2, label="EKF")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(f"{name}: path\n{TAG}", fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"{name}_path.png"), dpi=130)
    plt.close(fig)


def plot_states(name, gt, opt, enc_noisy, est, out):
    fig, axs = plt.subplots(5, 1, figsize=(9, 11), sharex=True)
    t = gt[:, 0]
    for i, ax in enumerate(axs):
        if i < 3:
            ax.plot(opt[:, 0], deg_if(i, opt[:, i + 1]), ".", ms=2,
                    color="0.7", label="noisy measurement")
        if i == 3:
            ax.plot(enc_noisy[:, 0], enc_noisy[:, 1], ".", ms=2,
                    color="0.7", label="noisy encoder")
        ax.plot(t, deg_if(i, gt[:, i + 1]), "k-", lw=1.5, label="ground truth")
        ax.plot(t, deg_if(i, est[:, i]), "-", color="tab:red", lw=1,
                label="EKF")
        ax.set_ylabel(STATE_NAMES[i])
        ax.grid(alpha=0.3)
    axs[0].legend(loc="best", fontsize=8)
    axs[-1].set_xlabel("time [s]")
    fig.suptitle(f"{name}: all estimated states\n{TAG}")
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"{name}_states.png"), dpi=130)
    plt.close(fig)


def plot_noise(name, gt, opt, est, out, zoom_s=3.0):
    """
    Make the added OptiTrack noise visible.

    Top three rows: deviation from the ground truth for x, y (cm) and theta (deg)
    - grey dots = noisy OptiTrack measurement - truth  (the added noise)
    - red line  = EKF estimate - truth                 (what is left after filtering)
    Bottom row: raw x values in a short zoomed window.
    """
    t = gt[:, 0]
    dm = opt[:, 1:4] - gt[:, 1:4]
    dm[:, 2] = wrap(dm[:, 2])
    de = est[:, :3] - gt[:, 1:4]
    de[:, 2] = wrap(de[:, 2])
    fig, axs = plt.subplots(4, 1, figsize=(10, 11))
    labels = ["x deviation [cm]", "y deviation [cm]", "theta deviation [deg]"]
    scale = [100.0, 100.0, 180.0 / math.pi]
    for i in range(3):
        ax = axs[i]
        ax.plot(t, dm[:, i] * scale[i], ".", ms=3, color="0.55",
                label=f"noisy OptiTrack - truth (std {np.std(dm[:, i]) * scale[i]:.2f})")
        ax.plot(t, de[:, i] * scale[i], "-", color="tab:red", lw=1.0,
                label=f"EKF - truth (std {np.nanstd(de[:, i]) * scale[i]:.2f})")
        ax.axhline(0, color="k", lw=0.6)
        ax.set_ylabel(labels[i])
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    axs[2].set_xlabel("time [s]")
    # zoomed raw x, in the middle of the recording
    mid = t[0] + 0.5 * (t[-1] - t[0])
    m = (t >= mid - zoom_s / 2) & (t <= mid + zoom_s / 2)
    ax = axs[3]
    ax.plot(t[m], opt[m, 1], ".", ms=5, color="0.55", label="noisy OptiTrack x")
    ax.plot(t[m], gt[m, 1], "k-", lw=1.8, label="ground truth x")
    ax.plot(t[m], est[m, 0], "-", color="tab:red", lw=1.2, label="EKF x")
    ax.set_ylabel("x [m]")
    ax.set_xlabel(f"time [s]  (zoom: {zoom_s:g} s window)")
    ax.grid(alpha=0.3)
    ax.legend(loc="best", fontsize=8)
    fig.suptitle(f"{name}: added OptiTrack noise vs EKF\n{TAG}")
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"{name}_noise.png"), dpi=130)
    plt.close(fig)


def plot_errors(name, gt, est, var, out):
    fig, axs = plt.subplots(5, 1, figsize=(9, 11), sharex=True)
    t = gt[:, 0]
    e = errors(est, gt)
    for i, ax in enumerate(axs):
        s2 = 2 * np.sqrt(var[:, i])
        ax.fill_between(t, deg_if(i, -s2), deg_if(i, s2), color="tab:blue",
                        alpha=0.2, label="±2σ from P")
        ax.plot(t, deg_if(i, e[:, i]), color="tab:red", lw=0.8, label="error")
        ax.axhline(0, color="k", lw=0.5)
        ax.set_ylabel("err " + STATE_NAMES[i])
        ax.grid(alpha=0.3)
    axs[0].legend(loc="best", fontsize=8)
    axs[-1].set_xlabel("time [s]")
    fig.suptitle(f"{name}: estimation error and filter uncertainty\n{TAG}")
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"{name}_errors.png"), dpi=130)
    plt.close(fig)


def plot_sweep(name, label, factors, results, gt, runs_by_factor, out, fname):
    """
    Plot the effect of a Q or R sweep.

    Left: v and theta over time for low / nominal / high factor.
    Right: RMSE vs factor.
    """
    fig = plt.figure(figsize=(12, 7))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.6, 1])
    t = gt[:, 0]
    show = [factors[0], 1.0, factors[-1]]
    colors = ["tab:blue", "tab:green", "tab:orange"]
    for row, (i, ylab) in enumerate([(3, "v [m/s]"), (2, "theta [deg]")]):
        ax = fig.add_subplot(gs[row, 0])
        ax.plot(t, deg_if(i, gt[:, i + 1]), "k-", lw=1.5, label="ground truth")
        for f, c in zip(show, colors):
            ax.plot(t, deg_if(i, runs_by_factor[f][:, i]), color=c, lw=0.9,
                    label=f"{label} × {f:g}")
        ax.set_ylabel(ylab)
        ax.grid(alpha=0.3)
        if row == 0:
            ax.legend(fontsize=8)
        else:
            ax.set_xlabel("time [s]")
    for row, (key, ylab) in enumerate([("pos_m", "RMSE position [m]"),
                                       ("theta_deg", "RMSE theta [deg]")]):
        ax = fig.add_subplot(gs[row, 1])
        ax.plot(factors, [results[f][key] for f in factors], "o-")
        ax.set_xscale("log")
        ax.set_ylabel(ylab)
        ax.grid(alpha=0.3, which="both")
        if row == 1:
            ax.set_xlabel(f"{label} factor (× nominal σ)")
    fig.suptitle(f"{name}: effect of {label}\nnominal (× 1): {TAG}")
    fig.tight_layout()
    fig.savefig(os.path.join(out, fname), dpi=130)
    plt.close(fig)


# ----------------------------------------------------------------------------
def fmt_row(cells):
    return "| " + " | ".join(cells) + " |"


def main():
    global SIGMA_A, SIGMA_ALPHA, SIGMA_OPT, SIGMA_ENC, TAG, Q_MODEL, R_FILTER
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("scenarios", nargs="+",
                    help="CSV prefixes, e.g. bags/bag_straight")
    ap.add_argument("--body", default=None, help="rigid_body_name of the car")
    ap.add_argument("--encoder-topic", default="/ackermann_drive_feedback")
    ap.add_argument("--encoder", choices=["v", "v_omega"], default="v",
                    help="v: encoder measures speed only (like ekf_math.py); "
                         "v_omega: also omega = v tan(steer) / wheelbase")
    ap.add_argument("--yaw-offset", type=float, default=0.0,
                    help="YAW_OFFSET in degrees, subtracted from OptiTrack yaw")
    ap.add_argument("--window", action="append", default=[],
                    metavar="NAME=START:END",
                    help="use only this time span (s) of one scenario, e.g. "
                         "--window bag_static=0:60 (repeatable)")
    ap.add_argument("--sigma-a", type=float, default=None,
                    help=f"process noise, linear acceleration [m/s^2] "
                         f"(default {SIGMA_A})")
    ap.add_argument("--sigma-alpha", type=float, default=None,
                    help=f"process noise, angular acceleration [rad/s^2] "
                         f"(default {SIGMA_ALPHA})")
    ap.add_argument("--sigma-opt-xy", type=float, default=None,
                    help=f"OptiTrack x/y noise [m], added AND used as R "
                         f"(default {SIGMA_OPT[0]})")
    ap.add_argument("--sigma-opt-theta", type=float, default=None,
                    help=f"OptiTrack theta noise [rad], added AND used as R "
                         f"(default {SIGMA_OPT[2]})")
    ap.add_argument("--sigma-enc", type=float, default=None,
                    help=f"encoder speed noise [m/s], added AND used as R "
                         f"(default {SIGMA_ENC})")
    ap.add_argument("--enc-scale", type=float, default=1.0,
                    help="multiply the encoder speed by this factor before the "
                         "EKF uses it (e.g. 0.78); the script prints the factor "
                         "it measures from the bag")
    ap.add_argument("--v-reference", choices=["optitrack", "encoder"],
                    default="optitrack",
                    help="reference for v: speed calculated from OptiTrack "
                         "(default) or the recorded encoder speed")
    ap.add_argument("--q-model", choices=["discrete", "node"], default="discrete",
                    help="node: build Q exactly like ekf_math.py "
                         "(Phi*diag(0,0,0,sa^2,sw^2)*Phi^T*dt)")
    ap.add_argument("--r-xy", type=float, default=None,
                    help="R the FILTER assumes for OptiTrack x/y [m] (r_optitrack)")
    ap.add_argument("--r-theta", type=float, default=None,
                    help="R the FILTER assumes for OptiTrack theta [rad]")
    ap.add_argument("--r-v", type=float, default=None,
                    help="R the FILTER assumes for the encoder speed [m/s] (r_encoder)")
    ap.add_argument("--label", default="",
                    help='name shown in every plot title, e.g. "new Q"')
    ap.add_argument("--runs", type=int, default=20,
                    help="Monte Carlo runs per setting")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="results")
    args = ap.parse_args()

    if args.sigma_a is not None:
        SIGMA_A = args.sigma_a
    if args.sigma_alpha is not None:
        SIGMA_ALPHA = args.sigma_alpha
    SIGMA_OPT = SIGMA_OPT.copy()
    if args.sigma_opt_xy is not None:
        SIGMA_OPT[0] = SIGMA_OPT[1] = args.sigma_opt_xy
    if args.sigma_opt_theta is not None:
        SIGMA_OPT[2] = args.sigma_opt_theta
    if args.sigma_enc is not None:
        SIGMA_ENC = args.sigma_enc
    Q_MODEL = args.q_model
    if any(v is not None for v in (args.r_xy, args.r_theta, args.r_v)):
        R_FILTER = (args.r_xy if args.r_xy is not None else SIGMA_OPT[0],
                    args.r_theta if args.r_theta is not None else SIGMA_OPT[2],
                    args.r_v if args.r_v is not None else SIGMA_ENC)
    TAG = (f"σa = {SIGMA_A:g} m/s², σα = {SIGMA_ALPHA:g} rad/s²   |   "
           f"σxy = {SIGMA_OPT[0]:g} m, σθ = {SIGMA_OPT[2]:g} rad, "
           f"σv = {SIGMA_ENC:g} m/s")
    if args.v_reference == "encoder":
        TAG += "   |   v reference: recorded encoder"
    if R_FILTER:
        TAG += (f"\nfilter R: xy {R_FILTER[0]:g} m, θ {R_FILTER[1]:g} rad, "
                f"v {R_FILTER[2]:g} m/s")
    if Q_MODEL == "node":
        TAG += "  (Q as in ekf_math.py)"
    if args.enc_scale != 1.0:
        TAG += f", encoder × {args.enc_scale:g}"
    if args.label:
        TAG = f"{args.label}:  {TAG}"
    print(f"Settings: sigma_a={SIGMA_A} m/s^2, sigma_alpha={SIGMA_ALPHA} rad/s^2, "
          f"sigma_opt={SIGMA_OPT.tolist()}, sigma_enc={SIGMA_ENC} m/s")

    os.makedirs(args.out, exist_ok=True)
    yaw_off = math.radians(args.yaw_offset)
    windows = {}
    for w in args.window:
        try:
            name, span = w.split("=")
            a, b = span.split(":")
            windows[name] = (float(a), float(b))
        except ValueError:
            raise SystemExit(f"--window '{w}': use NAME=START:END, "
                             "e.g. bag_static=0:60")
    csv_rows = []
    md = ["# EKF evaluation: recorded OptiTrack + generated noise", "",
          f"- Monte Carlo runs per setting: {args.runs}",
          f"- Encoder model: `{args.encoder}`, topic `{args.encoder_topic}`",
          f"- Nominal: σa = {SIGMA_A} m/s², σα = {SIGMA_ALPHA} rad/s², "
          f"σ_opt = {SIGMA_OPT.tolist()} (m, m, rad), σ_enc = {SIGMA_ENC} m/s",
          f"- YAW_OFFSET used: {args.yaw_offset:.1f}°",
          "- RMSE ignores the first 1 s (filter convergence).", ""]

    for prefix in args.scenarios:
        prefix = os.path.expanduser(prefix.rstrip("/"))
        name = os.path.basename(prefix)
        pose, enc, body = load_scenario(prefix, args.body, args.encoder_topic,
                                        yaw_off, windows.get(name))
        if name in windows:
            print(f"\n   using only {windows[name][0]:g}-{windows[name][1]:g} s"
                  f" of {name}")
        gt = ground_truth(pose)
        # encoder scale: ground-truth speed / encoder speed while driving steadily
        v_gt_at_enc = np.interp(enc[:, 0], gt[:, 0], gt[:, 4])
        steady = (v_gt_at_enc > 0.3) & (enc[:, 1] > 0.3)
        if steady.sum() > 10:
            scale = float(np.median(v_gt_at_enc[steady] / enc[steady, 1]))
            print(f"   encoder scale measured: {scale:.3f} "
                  f"(ground truth / encoder while driving; 1.0 = correct)")
        if args.enc_scale != 1.0:
            enc = enc.copy()
            enc[:, 1] *= args.enc_scale
        if args.v_reference == "encoder":
            if len(enc) < 2:
                raise SystemExit(f"{name}: --v-reference encoder needs encoder data")
            gt = gt.copy()
            gt[:, 4] = np.interp(gt[:, 0], enc[:, 0], enc[:, 1])
        dur = pose[-1, 0] - pose[0, 0]
        off = estimate_yaw_offset(pose)
        opt_rate = (len(pose) - 1) / dur
        enc_rate = ((len(enc) - 1) / (enc[-1, 0] - enc[0, 0])) if len(enc) > 1 else 0.0
        print(f"\n== {name}: body '{body}', {dur:.1f} s, OptiTrack "
              f"{opt_rate:.0f} Hz, encoder {enc_rate:.0f} Hz")
        if off is not None:
            print(f"   heading - direction of travel = {math.degrees(off):+.1f}°"
                  " (remaining yaw offset, should be ~0)")

        # nominal single run for the plots
        rng = np.random.default_rng(args.seed)
        opt, enc_n = make_measurements(pose, enc, 1.0, rng)
        est, var = run_ekf(opt, enc_n, encoder_mode=args.encoder)
        plot_path(name, gt, opt, est, args.out)
        plot_states(name, gt, opt, enc_n, est, args.out)
        plot_errors(name, gt, est, var, args.out)
        plot_noise(name, gt, opt, est, args.out)

        kw = {"encoder_mode": args.encoder}
        nominal = monte_carlo(pose, enc, gt, args.runs, args.seed, **kw)
        meas = meas_rmse(pose, gt, args.runs, args.seed)

        # Q sweep
        q_res, q_runs = {}, {}
        for f in Q_FACTORS:
            q_res[f] = monte_carlo(pose, enc, gt, args.runs, args.seed,
                                   q_factor=f, **kw)
            q_runs[f], _ = run_ekf(opt, enc_n, q_factor=f, **kw)
        plot_sweep(name, "Q (process noise)", Q_FACTORS, q_res, gt, q_runs,
                   args.out, f"{name}_q_effect.png")

        # R sweep (filter's assumed R, injected noise fixed)
        r_res, r_runs = {}, {}
        for f in R_FACTORS:
            r_res[f] = monte_carlo(pose, enc, gt, args.runs, args.seed,
                                   r_factor=f, **kw)
            r_runs[f], _ = run_ekf(opt, enc_n, r_factor=f, **kw)
        plot_sweep(name, "R (measurement noise)", R_FACTORS, r_res, gt, r_runs,
                   args.out, f"{name}_r_effect.png")

        # injected noise level (R matched)
        n_res = {f: monte_carlo(pose, enc, gt, args.runs, args.seed,
                                noise_factor=f, **kw) for f in NOISE_FACTORS}
        n_meas = {f: meas_rmse(pose, gt, args.runs, args.seed, f)
                  for f in NOISE_FACTORS}

        # ---- tables
        keys = ["pos_m", "theta_deg", "v_ms", "omega_rads"]
        head = ["setting", "pos [m]", "θ [°]", "v [m/s]", "ω [rad/s]"]
        md += [f"## {name}", "",
               f"Rigid body `{body}`, {dur:.1f} s, OptiTrack {opt_rate:.0f} Hz,"
               f" encoder {enc_rate:.0f} Hz.", "",
               f"Raw noisy OptiTrack RMSE: position {meas['pos_m']:.4f} m, "
               f"θ {meas['theta_deg']:.2f}°.", "",
               "![path](%s_path.png)" % name, "",
               "![states](%s_states.png)" % name, "",
               "![errors](%s_errors.png)" % name, "",
               "### Process noise Q", "",
               fmt_row(["σa, σα × factor"] + head[1:]),
               fmt_row(["---"] * 5)]
        for f in Q_FACTORS:
            md.append(fmt_row([f"{f:g}"] + [f"{q_res[f][k]:.4f}" for k in keys]))
            csv_rows.append([name, "Q", f] + [q_res[f][k] for k in keys])
        md += ["", "![Q](%s_q_effect.png)" % name, "",
               "### Measurement noise R (assumed by the filter)", "",
               fmt_row(["σ_opt, σ_enc × factor"] + head[1:]),
               fmt_row(["---"] * 5)]
        for f in R_FACTORS:
            md.append(fmt_row([f"{f:g}"] + [f"{r_res[f][k]:.4f}" for k in keys]))
            csv_rows.append([name, "R", f] + [r_res[f][k] for k in keys])
        md += ["", "![R](%s_r_effect.png)" % name, "",
               "### Injected sensor noise level (R matched)", "",
               fmt_row(["noise × factor", "meas. pos [m]", "EKF pos [m]",
                        "meas. θ [°]", "EKF θ [°]", "EKF v [m/s]"]),
               fmt_row(["---"] * 6)]
        for f in NOISE_FACTORS:
            md.append(fmt_row([f"{f:g}", f"{n_meas[f]['pos_m']:.4f}",
                               f"{n_res[f]['pos_m']:.4f}",
                               f"{n_meas[f]['theta_deg']:.2f}",
                               f"{n_res[f]['theta_deg']:.2f}",
                               f"{n_res[f]['v_ms']:.4f}"]))
            csv_rows.append([name, "noise", f] +
                            [n_res[f][k] for k in keys])
        md.append("")
        csv_rows.append([name, "nominal", 1.0] + [nominal[k] for k in keys])

        print(f"   nominal RMSE: pos {nominal['pos_m']:.4f} m, "
              f"θ {nominal['theta_deg']:.2f}°, v {nominal['v_ms']:.4f} m/s, "
              f"ω {nominal['omega_rads']:.4f} rad/s "
              f"(raw meas. pos {meas['pos_m']:.4f} m)")

    with open(os.path.join(args.out, "results.md"), "w") as f:
        f.write("\n".join(md))
    with open(os.path.join(args.out, "results.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["scenario", "experiment", "factor", "rmse_pos_m",
                    "rmse_theta_deg", "rmse_v_ms", "rmse_omega_rads"])
        w.writerows(csv_rows)
    print(f"\nPlots and tables written to {args.out}/")


if __name__ == "__main__":
    main()
