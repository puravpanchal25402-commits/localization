#!/usr/bin/env python3
"""
Read a ROS 2 bag directly and plot the recorded data with matplotlib.

No CSV step: rosbag2_py reads the .db3 file, matplotlib draws the graphs.

Needs ROS sourced (for rosbag2_py and the message types) AND matplotlib:
    source /opt/ros/humble/setup.bash
    source ~/gitlab/swachhbot_localization/install/setup.bash
    cd ~/gitlab/swachhbot_localization
    poetry run python ~/bags/plot_bag_direct.py ~/bags/bag_circle --show

Command line arguments:
    bag            the bag FOLDER (the one with metadata.yaml inside)
    --body NAME    rigid_body_name of your car (asked for if several are found)
    --show         also open an interactive window (zoom, pan)

Output: <bag>_raw.png next to the bag folder.
"""

import argparse
import os

import matplotlib.pyplot as plt
import numpy as np

POSE_TOPIC = "/pose_modelcars"
ENCODER_TOPICS = ("/ackermann_drive_feedback", "/ackermann_drive")


def quat_to_yaw(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y ** 2 + q.z ** 2))


def storage_id(bag):
    """Read the storage type (sqlite3 or mcap) from metadata.yaml."""
    try:
        with open(os.path.join(bag, "metadata.yaml")) as f:
            for line in f:
                if "storage_identifier:" in line:
                    return line.split(":", 1)[1].strip()
    except FileNotFoundError:
        raise SystemExit(f"No metadata.yaml in '{bag}'. Pass the bag FOLDER.")
    return "sqlite3"


def read_bag(bag):
    """
    Return poses per rigid body and encoder data per topic.

    poses[name]   -> array of [t, x, y, z, yaw]
    encoder[topic] -> array of [t, speed, steering_angle]
    t = time the bag recorded the message, in seconds.
    """
    try:
        from rclpy.serialization import deserialize_message
        from rosbag2_py import (ConverterOptions, SequentialReader,
                                StorageOptions)
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        raise SystemExit("rosbag2_py not found. Source ROS first:\n"
                         "  source /opt/ros/humble/setup.bash\n"
                         "  source ~/gitlab/swachhbot_localization/install/"
                         "setup.bash")

    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag, storage_id=storage_id(bag)),
                ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    print("Topics in the bag:")
    for name, typ in types.items():
        print(f"  {name}  [{typ}]")

    wanted = [POSE_TOPIC] + [t for t in ENCODER_TOPICS if t in types]
    msg_class = {}
    for topic in wanted:
        if topic in types:
            try:
                msg_class[topic] = get_message(types[topic])
            except (ModuleNotFoundError, AttributeError, ValueError):
                raise SystemExit(
                    f"Message type {types[topic]} not found. Source the "
                    "workspace that has it (install/setup.bash).")

    poses, encoder = {}, {}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in msg_class:
            continue
        msg = deserialize_message(data, msg_class[topic])
        t = t_ns * 1e-9
        if topic == POSE_TOPIC:
            for rb in msg.rigidbodies:
                p = rb.pose.position
                poses.setdefault(rb.rigid_body_name, []).append(
                    [t, p.x, p.y, p.z, quat_to_yaw(rb.pose.orientation)])
        else:
            encoder.setdefault(topic, []).append(
                [t, msg.speed, msg.steering_angle])

    return ({k: np.array(v) for k, v in poses.items()},
            {k: np.array(v) for k, v in encoder.items()})


def pick_body(poses, body):
    names = sorted(poses)
    if not names:
        raise SystemExit(f"No messages on {POSE_TOPIC} in this bag.")
    if body is None:
        if len(names) == 1:
            return names[0]
        raise SystemExit(f"Several rigid bodies in the bag: {names}\n"
                         "Choose yours with --body <name>")
    if body not in poses:
        raise SystemExit(f"'{body}' not found. Rigid bodies in the bag: {names}")
    return body


def plot(title, pose, enc, out, show):
    t0 = min([pose[0, 0]] + [e[0, 0] for e in enc.values()])
    t, x, y, z, yaw = pose.T
    t = t - t0
    duration = max(t[-1] - t[0], 1e-9)

    print(f"\nDuration   : {duration:.1f} s")
    print(f"OptiTrack  : {len(t)} poses, {(len(t) - 1) / duration:.0f} Hz")
    print(f"Distance   : {np.sum(np.hypot(np.diff(x), np.diff(y))):.2f} m")
    print(f"z range    : {z.min():.3f} to {z.max():.3f} m "
          "(should stay nearly constant)")
    for topic, e in enc.items():
        print(f"{topic}: {len(e)} messages, speed "
              f"{e[:, 1].min():.2f} to {e[:, 1].max():.2f} m/s")

    fig = plt.figure(figsize=(14, 9))
    gs = fig.add_gridspec(4, 2, width_ratios=[1, 1.4])

    ax = fig.add_subplot(gs[:, 0])
    ax.plot(x, y, "-", color="tab:blue", lw=1.5)
    ax.plot(x[0], y[0], "o", color="tab:green", ms=9, label="start")
    ax.plot(x[-1], y[-1], "s", color="tab:red", ms=9, label="end")
    step = max(1, int(len(t) / max(duration, 1)))     # one arrow per ~1 s
    ax.quiver(x[::step], y[::step], np.cos(yaw[::step]), np.sin(yaw[::step]),
              angles="xy", scale=25, width=0.004, color="0.4",
              label="heading (yaw)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Path from above (OptiTrack)")
    ax.grid(alpha=0.3)
    ax.legend()

    ax1 = fig.add_subplot(gs[0, 1])
    ax1.plot(t, x, label="x")
    ax1.plot(t, y, label="y")
    ax1.set_ylabel("position [m]")
    ax1.legend()

    ax2 = fig.add_subplot(gs[1, 1], sharex=ax1)
    ax2.plot(t, np.degrees(yaw), color="tab:purple")
    ax2.set_ylabel("yaw [deg]")

    ax3 = fig.add_subplot(gs[2, 1], sharex=ax1)
    ax4 = fig.add_subplot(gs[3, 1], sharex=ax1)
    for topic, e in enc.items():
        te = e[:, 0] - t0
        ax3.plot(te, e[:, 1], ".-", ms=3, label=topic)
        ax4.plot(te, np.degrees(e[:, 2]), ".-", ms=3, label=topic)
    if enc:
        ax3.legend(fontsize=8)
    else:
        ax3.text(0.5, 0.5, "no encoder topic in this bag",
                 transform=ax3.transAxes, ha="center")
    ax3.set_ylabel("speed [m/s]")
    ax4.set_ylabel("steering [deg]")
    ax4.set_xlabel("time [s]")
    for a in (ax1, ax2, ax3, ax4):
        a.grid(alpha=0.3)

    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(f"Saved {out}")
    if show:
        plt.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", help="bag folder, e.g. ~/bags/bag_circle")
    ap.add_argument("--body", default=None, help="rigid_body_name of your car")
    ap.add_argument("--show", action="store_true", help="open a window too")
    args = ap.parse_args()

    bag = os.path.expanduser(args.bag.rstrip("/"))
    poses, enc = read_bag(bag)
    body = pick_body(poses, args.body)
    print(f"\nRigid body : {body}")
    name = os.path.basename(bag)
    plot(f"{name}: recorded data ({body})", poses[body], enc,
         bag + "_raw.png", args.show)


if __name__ == "__main__":
    main()
