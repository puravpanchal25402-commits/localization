#!/usr/bin/env python3
"""
Live plot of the EKF while it runs: OptiTrack vs. EKF, encoder vs. EKF.

Works live on the car and with a bag (ros2 bag play --clock).

Run (with ROS sourced, same ROS_DOMAIN_ID as the car):
    python3 live_plot.py                                    # car 5, live
    python3 live_plot.py --ros-args -p rigid_body_name:="'<name>'"   # another car
    python3 live_plot.py --ros-args -p use_sim_time:=true -p rigid_body_name:="'<name>'"   # bag

Parameters (all optional):
    rigid_body_name  OptiTrack body to compare with      (default "5")
    window           seconds shown in the time plots      (default 30.0)
    odom_topic       EKF output                           (default /localization/vehicle_state)
    encoder_topic    encoder feedback                     (default /ackermann_drive_feedback)
    save             PNG written when the window closes   (default live_plot.png)

Left: path from above (OptiTrack = ground truth, EKF = estimate).
Right: x, y, theta, v, omega over time.
"""

import math
import sys
import threading
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDrive
from matplotlib.animation import FuncAnimation
from mocap4r2_msgs.msg import RigidBodies
from nav_msgs.msg import Odometry
from rclpy.node import Node

PATH_POINTS = 6000      # how many points of the path are kept
TIME_POINTS = 20000     # how many points per time series are kept
# smallest axis range shown, so sub-millimetre sensor jitter of a standing
# car is not zoomed up to fill the whole plot
MIN_SPAN = [0.2, 0.2, 10.0, 0.2, 0.2]   # x [m], y [m], theta [deg], v, omega
MIN_SPAN_PATH = 1.0                     # path plot [m]


def fit_limits(ax, values, span, axis="y"):
    """
    Set the axis range from the data on every update (follows the car).

    The range is never smaller than `span`, so sensor jitter is not zoomed up.
    """
    vals = [np.asarray(v, dtype=float) for v in values if len(v)]
    if not vals:
        return
    v = np.concatenate(vals)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return
    lo, hi = float(v.min()), float(v.max())
    pad = 0.05 * (hi - lo)
    lo, hi = lo - pad, hi + pad
    if hi - lo < span:
        mid = 0.5 * (lo + hi)
        lo, hi = mid - span / 2, mid + span / 2
    (ax.set_ylim if axis == "y" else ax.set_xlim)(lo, hi)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LivePlotData(Node):
    """Collects the three topics into buffers that the plot reads."""

    def __init__(self):
        super().__init__("ekf_live_plot")
        self.declare_parameter("rigid_body_name", "5")
        self.declare_parameter("window", 30.0)
        self.declare_parameter("odom_topic", "/localization/vehicle_state")
        self.declare_parameter("encoder_topic", "/ackermann_drive_feedback")
        self.declare_parameter("save", "live_plot.png")
        self.body = str(self.get_parameter("rigid_body_name").value)
        self.window = float(self.get_parameter("window").value)
        self.save = str(self.get_parameter("save").value)
        odom_topic = self.get_parameter("odom_topic").value
        enc_topic = self.get_parameter("encoder_topic").value

        self.lock = threading.Lock()
        self.t0 = None
        # [t, x, y, theta]
        self.opt = deque(maxlen=TIME_POINTS)
        # [t, x, y, theta, v, omega]
        self.ekf = deque(maxlen=TIME_POINTS)
        # [t, speed]
        self.enc = deque(maxlen=TIME_POINTS)

        self.create_subscription(RigidBodies, "/pose_modelcars", self.on_opt, 10)
        self.create_subscription(Odometry, odom_topic, self.on_ekf, 10)
        self.create_subscription(AckermannDrive, enc_topic, self.on_enc, 10)
        self.get_logger().info(
            f"Live plot: body '{self.body}', EKF on {odom_topic}, "
            f"encoder on {enc_topic}")

    def now(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def on_opt(self, msg):
        for rb in msg.rigidbodies:
            if rb.rigid_body_name == self.body:
                p = rb.pose.position
                with self.lock:
                    self.opt.append((self.now(), p.x, p.y,
                                     yaw_of(rb.pose.orientation)))
                return

    def on_ekf(self, msg):
        p = msg.pose.pose.position
        tw = msg.twist.twist
        with self.lock:
            self.ekf.append((self.now(), p.x, p.y,
                             yaw_of(msg.pose.pose.orientation),
                             tw.linear.x, tw.angular.z))

    def on_enc(self, msg):
        with self.lock:
            self.enc.append((self.now(), msg.speed))

    def snapshot(self):
        with self.lock:
            return (np.array(self.opt).reshape(-1, 4),
                    np.array(self.ekf).reshape(-1, 6),
                    np.array(self.enc).reshape(-1, 2))


def build_figure():
    fig = plt.figure(figsize=(14, 9))
    gs = fig.add_gridspec(5, 2, width_ratios=[1, 1.4])
    ax_path = fig.add_subplot(gs[:, 0])
    ax_path.set_title("Path from above")
    ax_path.set_xlabel("x [m]")
    ax_path.set_ylabel("y [m]")
    ax_path.set_aspect("equal", adjustable="box")
    ax_path.grid(alpha=0.3)

    axes = [fig.add_subplot(gs[i, 1]) for i in range(5)]
    for a in axes[1:]:
        a.sharex(axes[0])
    labels = ["x [m]", "y [m]", "theta [deg]", "v [m/s]", "omega [rad/s]"]
    for a, lab in zip(axes, labels):
        a.set_ylabel(lab)
        a.grid(alpha=0.3)
    axes[-1].set_xlabel("time [s]")

    L = {}
    L["path_opt"], = ax_path.plot([], [], "k-", lw=2, label="OptiTrack (ground truth)")
    L["path_ekf"], = ax_path.plot([], [], "-", color="tab:red", lw=1.2, label="EKF estimate")
    L["now_ekf"], = ax_path.plot([], [], "o", color="tab:red", ms=8)
    L["head"] = None
    ax_path.legend(loc="upper right", fontsize=8)

    for i, key in enumerate(["x", "y", "th"]):
        L[key + "_opt"], = axes[i].plot([], [], "k-", lw=1.5, label="OptiTrack")
        L[key + "_ekf"], = axes[i].plot([], [], "-", color="tab:red", lw=1, label="EKF")
    axes[0].legend(loc="upper left", fontsize=8)
    L["v_enc"], = axes[3].plot([], [], ".", color="0.6", ms=3, label="encoder")
    L["v_ekf"], = axes[3].plot([], [], "-", color="tab:red", lw=1, label="EKF")
    axes[3].legend(loc="upper left", fontsize=8)
    L["w_ekf"], = axes[4].plot([], [], "-", color="tab:red", lw=1, label="EKF")
    return fig, ax_path, axes, L


def main():
    rclpy.init(args=sys.argv)
    node = LivePlotData()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()

    fig, ax_path, axes, L = build_figure()
    title = fig.suptitle("waiting for data ...")

    def update(_frame):
        opt, ekf, enc = node.snapshot()
        if len(opt) == 0 and len(ekf) == 0:
            title.set_text(f"waiting for data ... (body '{node.body}', "
                           "check ROS_DOMAIN_ID and that the EKF node runs)")
            return []

        # ---- path (whole drive, last PATH_POINTS points)
        if len(opt):
            L["path_opt"].set_data(opt[-PATH_POINTS:, 1], opt[-PATH_POINTS:, 2])
        if len(ekf):
            L["path_ekf"].set_data(ekf[-PATH_POINTS:, 1], ekf[-PATH_POINTS:, 2])
            L["now_ekf"].set_data([ekf[-1, 1]], [ekf[-1, 2]])
            if L["head"] is not None:
                L["head"].remove()
            th = ekf[-1, 3]
            L["head"] = ax_path.annotate(
                "", xy=(ekf[-1, 1] + 0.25 * math.cos(th),
                        ekf[-1, 2] + 0.25 * math.sin(th)),
                xytext=(ekf[-1, 1], ekf[-1, 2]),
                arrowprops=dict(arrowstyle="->", color="tab:red", lw=2))
        po, pe = opt[-PATH_POINTS:], ekf[-PATH_POINTS:]
        xs = [po[:, 1] if len(po) else [], pe[:, 1] if len(pe) else []]
        ys = [po[:, 2] if len(po) else [], pe[:, 2] if len(pe) else []]
        # same range on both axes so the path is not distorted
        allx = np.concatenate([np.asarray(a, float) for a in xs if len(a)])
        ally = np.concatenate([np.asarray(a, float) for a in ys if len(a)])
        span = max(MIN_SPAN_PATH, np.ptp(allx) * 1.1, np.ptp(ally) * 1.1)
        cx, cy = 0.5 * (allx.min() + allx.max()), 0.5 * (ally.min() + ally.max())
        ax_path.set_xlim(cx - span / 2, cx + span / 2)
        ax_path.set_ylim(cy - span / 2, cy + span / 2)

        # ---- time plots (last `window` seconds)
        t_end = max(opt[-1, 0] if len(opt) else 0.0,
                    ekf[-1, 0] if len(ekf) else 0.0)
        t_start = t_end - node.window

        def win(a):
            return a[a[:, 0] >= t_start] if len(a) else a

        o, e, n = win(opt), win(ekf), win(enc)
        for i, key in enumerate(["x", "y", "th"]):
            col = i + 1
            if len(o):
                yo = np.degrees(o[:, col]) if key == "th" else o[:, col]
                L[key + "_opt"].set_data(o[:, 0], yo)
            if len(e):
                ye = np.degrees(e[:, col]) if key == "th" else e[:, col]
                L[key + "_ekf"].set_data(e[:, 0], ye)
        if len(n):
            L["v_enc"].set_data(n[:, 0], n[:, 1])
        if len(e):
            L["v_ekf"].set_data(e[:, 0], e[:, 4])
            L["w_ekf"].set_data(e[:, 0], e[:, 5])

        def col(a, i, deg=False):
            if not len(a):
                return []
            return np.degrees(a[:, i]) if deg else a[:, i]

        fit_limits(axes[0], [col(o, 1), col(e, 1)], MIN_SPAN[0])
        fit_limits(axes[1], [col(o, 2), col(e, 2)], MIN_SPAN[1])
        fit_limits(axes[2], [col(o, 3, True), col(e, 3, True)], MIN_SPAN[2])
        fit_limits(axes[3], [col(n, 1), col(e, 4)], MIN_SPAN[3])
        fit_limits(axes[4], [col(e, 5)], MIN_SPAN[4])
        axes[0].set_xlim(t_start, t_end + 0.5)

        # ---- live numbers in the title
        txt = f"body '{node.body}'   t = {t_end:.1f} s"
        if len(ekf):
            txt += (f"   EKF: x={ekf[-1, 1]:.3f} m  y={ekf[-1, 2]:.3f} m  "
                    f"θ={math.degrees(ekf[-1, 3]):.1f}°  v={ekf[-1, 4]:.2f} m/s  "
                    f"ω={ekf[-1, 5]:.2f} rad/s")
        stale = len(ekf) and t_end - ekf[-1, 0] > 1.0
        if stale:
            txt += (f"\n!! NO NEW EKF OUTPUT for {t_end - ekf[-1, 0]:.0f} s - "
                    "EKF node stopped or on another ROS_DOMAIN_ID !!")
        elif len(ekf) and len(opt):
            err = math.hypot(ekf[-1, 1] - opt[-1, 1], ekf[-1, 2] - opt[-1, 2])
            txt += f"\nposition difference EKF vs OptiTrack: {100 * err:.1f} cm"
        elif len(opt) and not len(ekf):
            txt += "\nOptiTrack OK, but no EKF output yet (is the EKF node running?)"
        title.set_text(txt)
        title.set_color("tab:red" if stale else "black")
        return []

    anim = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        if node.save:
            update(0)
            fig.savefig(node.save, dpi=130)
            print(f"Saved {node.save}")
        del anim
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
