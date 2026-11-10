"""
Localization module node for the SwachhBot project.

This module implements the ROS2 localization node. It fuses OptiTrack poses
and wheel encoder data with the Extended Kalman Filter of ekf_math.py and
periodically publishes the estimated state of the robot.

State vector x = [x, y, theta, v, omega]
"""

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import TransformStamped
from mocap4r2_msgs.msg import RigidBodies
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from localisation.ekf_math import SwachhBotEKF, quat_to_yaw


class SwachhbotLocalisation(Node):
    """
    ROS2 node responsible for robot localization.

    The node subscribes to the OptiTrack system and the encoder information.
    Every measurement is processed when it arrives (event driven): the EKF
    predicts over the time since the previous measurement and is then corrected
    with that sensor. A timer periodically publishes the vehicle state (and the
    TF transform map -> base_link).

    Attributes
    ----------
    counter_ : int
        Counts the number of timer callbacks.
    frequency_ : float
        Timer period in seconds.
    optitrack_sub
        Subscriber for OptiTrack rigid body messages.
    encoder_sub
        Subscriber for Ackermann drive messages.
    localisation_pub
        Publisher for the unified vehicle state.
    tf_broadcaster
        Broadcaster for the map -> base_link transform.
    timer_
        ROS2 timer used for periodic publishing.
    current_x : float
        Most recent X coordinate from tracking.
    current_y : float
        Most recent Y coordinate from tracking.
    current_velocity : float
        Most recent forward speed from encoders.
    ekf : SwachhBotEKF | None
        The filter, created at the first OptiTrack pose.
    t_last : float
        Time of the previous measurement in seconds.

    """

    def __init__(self) -> None:
        """Initialize the SwachhbotLocalisation node."""
        super().__init__("swachhbot_localisation")

        # ---------- Parameters ----------
        # name of the car's rigid body in /pose_modelcars
        self.declare_parameter("rigid_body_name", "5")
        self.declare_parameter("publish_tf", True)
        self.rigid_body_name: str = str(self.get_parameter("rigid_body_name").value)
        self.publish_tf: bool = self.get_parameter("publish_tf").value
        self._warned_missing: bool = False

        # ---------- Subscribers ----------
        self.optitrack_sub = self.create_subscription(
            RigidBodies,
            "/pose_modelcars",
            self.optitrack_callback,
            10,
        )

        self.encoder_sub = self.create_subscription(
            AckermannDrive,
            "/ackermann_drive_feedback",
            self.encoder_callback,
            10,
        )

        # ---------- Publishers ----------
        self.localisation_pub = self.create_publisher(
            Odometry, "/localization/vehicle_state", 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        # ---------- Internal States ----------
        self.current_x: float = 0.0
        self.current_y: float = 0.0
        self.current_velocity: float = 0.0

        # ---------- EKF ----------
        self.ekf: SwachhBotEKF | None = None  # created at the first OptiTrack pose (X0)
        self.t_last: float = 0.0

        # ---------- Timer ----------
        self.counter_: int = 0
        self.frequency_: float = 0.05  # Executes at 20 Hz

        self.get_logger().info(f"Publishing every {self.frequency_} second(s).")

        self.timer_ = self.create_timer(
            self.frequency_,
            self.timerCallback,
        )

        self.get_logger().info("Localization node started.")

    def now_sec(self) -> float:
        """Return the current ROS time in seconds."""
        return float(self.get_clock().now().nanoseconds * 1e-9)

    # ---------- Callbacks ----------
    def optitrack_callback(self, msg: RigidBodies) -> None:
        """
        Handle OptiTrack rigid body pose messages.

        The first pose starts the filter (X0 = [x, y, theta, 0, 0]). Every later
        pose predicts the EKF to the current time and corrects it with x, y, theta.

        Parameters
        ----------
        msg : RigidBodies
            Message containing tracking positions of rigid bodies.

        """
        body = next((rb for rb in msg.rigidbodies
                     if rb.rigid_body_name == self.rigid_body_name), None)
        if body is None:
            if not self._warned_missing:
                names = [rb.rigid_body_name for rb in msg.rigidbodies]
                self.get_logger().warn(
                    f"Rigid body '{self.rigid_body_name}' not in /pose_modelcars "
                    f"(available: {names})"
                )
                self._warned_missing = True
            return
        self._warned_missing = False

        p, q = body.pose.position, body.pose.orientation
        self.current_x = p.x
        self.current_y = p.y
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        now = self.now_sec()

        if self.ekf is None:
            self.ekf = SwachhBotEKF([p.x, p.y, yaw, 0.0, 0.0])  # X0: first pose
            self.t_last = now
            self.get_logger().info("EKF started at the first OptiTrack pose.")
            return

        self.ekf.predict(now - self.t_last)
        self.t_last = now
        self.ekf.update_optitrack(p.x, p.y, yaw)

        self.get_logger().debug(
            f"Received /pose_modelcars -> X: {self.current_x:.2f}, Y: {self.current_y:.2f}"
        )

    def encoder_callback(self, msg: AckermannDrive) -> None:
        """
        Handle vehicle drive and wheel encoder speed messages.

        Predicts the EKF to the current time and corrects it with the speed v.
        Messages before the first OptiTrack pose are ignored.

        Parameters
        ----------
        msg : AckermannDrive
            Message containing vehicle speed and steering data.

        """
        self.current_velocity = msg.speed

        if self.ekf is None:
            return  # wait until OptiTrack has seen the robot

        now = self.now_sec()
        self.ekf.predict(now - self.t_last)
        self.t_last = now
        self.ekf.update_encoder(msg.speed)

        self.get_logger().debug(
            f"Received /ackermann_drive_feedback -> Speed: {self.current_velocity:.2f}"
        )

    def timerCallback(self) -> None:
        """
        Publish the current localized robot state.

        This callback is executed periodically by the ROS timer. It publishes the
        latest EKF estimate as Odometry. Before the filter has started, the last
        raw measurements are published with zero covariance.
        """
        if self.ekf is None:
            state = np.array([self.current_x, self.current_y, 0.0, self.current_velocity, 0.0])
            cov = np.zeros((5, 5))
        else:
            state = self.ekf.X
            cov = self.ekf.P
        x, y, theta, v, w = (float(val) for val in state)
        stamp = self.get_clock().now().to_msg()
        qz, qw = float(np.sin(theta / 2)), float(np.cos(theta / 2))

        state_msg = Odometry()

        # Populate header metadata
        state_msg.header.stamp = stamp
        state_msg.header.frame_id = "map"
        state_msg.child_frame_id = "base_link"

        # Estimated pose
        state_msg.pose.pose.position.x = x
        state_msg.pose.pose.position.y = y
        state_msg.pose.pose.orientation.z = qz
        state_msg.pose.pose.orientation.w = qw

        # Estimated velocities
        state_msg.twist.twist.linear.x = v
        state_msg.twist.twist.angular.z = w

        # Covariance: 6x6 row-major [x y z roll pitch yaw]
        pose_cov = np.zeros((6, 6))
        pose_cov[:2, :2] = cov[:2, :2]
        pose_cov[5, 5] = cov[2, 2]
        twist_cov = np.zeros((6, 6))
        twist_cov[0, 0] = cov[3, 3]
        twist_cov[5, 5] = cov[4, 4]
        state_msg.pose.covariance = pose_cov.ravel().tolist()
        state_msg.twist.covariance = twist_cov.ravel().tolist()

        # Publish data structure for Path Planning & HMI nodes
        self.localisation_pub.publish(state_msg)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = "map"
            tf_msg.child_frame_id = "base_link"
            tf_msg.transform.translation.x = x
            tf_msg.transform.translation.y = y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        self.counter_ += 1


def main(args: list[str] | None = None) -> None:
    """
    Start the SwachhbotLocalisation node.

    Parameters
    ----------
    args : list[str] | None
        Optional command-line arguments passed to ROS2.

    """
    rclpy.init(args=args)

    node = SwachhbotLocalisation()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
