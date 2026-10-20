"""Localization module node for the SwachhBot project.

This module implements the ROS2 localization node. It fuses OptiTrack poses
and wheel encoder data with an Extended Kalman Filter (EKF) and periodically
publishes the estimated state of the robot.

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

SIGMA_A = 0.7  # sigma_a : forward acceleration
SIGMA_ALPHA = 1.5  # sigma_alpha : turning acceleration

# initial conditions where the robot is placed in known position in the model city
X0 = np.array([[1.0], [1.0], [1.0], [0.0], [0.0]])  # x_0
P0 = np.diag([0.01**2, 0.01**2, 0.01**2, 0.01**2, 0.01**2])  # P_0 : high confidence
S_A = np.diag([SIGMA_A**2, SIGMA_ALPHA**2])  # S_a = E[w w^T]  (2x2)

YAW_OFFSET = 0.0  # [rad] OptiTrack heading when the robot faces map +X
WHEELBASE = 0.3  # [m] distance between the axles (TODO: measure on the model car)

# H matrix for Wheel encoder: v, w
#                   x  y  th v  w
H_ENC = np.array([[0, 0, 0, 1, 0],  # v
                  [0, 0, 0, 0, 1]], dtype=float)  # w
R_ENC = np.diag([0.02**2,  # sigma_v
                 0.02**2])  # sigma_w

# Optitrack: x, y, th
H_OPTI = np.array([[1, 0, 0, 0, 0],  # x
                   [0, 1, 0, 0, 0],  # y
                   [0, 0, 1, 0, 0]], dtype=float)  # th
R_OPTI = np.diag([0.01**2,  # sigma_x
                  0.01**2,  # sigma_y
                  0.02**2])  # sigma_th

# name: (H, R, index of the angle in z or None)
SENSORS = {
    "encoder": (H_ENC, R_ENC, None),
    "optitrack": (H_OPTI, R_OPTI, 2),  # z[2] is th -> wrap the innovation
}


def wrap(angle: float) -> float:
    """Wrap an angle to [-pi, pi].

    Args:
        angle: Angle in radians.

    Returns:
        Wrapped angle in radians.
    """
    return float((angle + np.pi) % (2 * np.pi) - np.pi)


def dynamic_model(x_prev: np.ndarray, dt: float) -> np.ndarray:
    """Dynamic model for the robot (constant velocity and turn rate).

    Args:
        x_prev: Previous state vector [x, y, theta, v, omega].
        dt: Time step in seconds.

    Returns:
        Predicted state vector.
    """
    x, y, theta, v, w = x_prev.ravel()
    return np.array([[x + v * np.cos(theta) * dt],
                     [y + v * np.sin(theta) * dt],
                     [wrap(theta + w * dt)],
                     [v],
                     [w]])


def phi_jacobian(x_prev: np.ndarray, dt: float) -> np.ndarray:
    """Jacobian of the dynamic model with respect to the state.

    Args:
        x_prev: Previous state vector [x, y, theta, v, omega].
        dt: Time step in seconds.

    Returns:
        Jacobian matrix Phi (5x5).
    """
    theta, v = x_prev[2, 0], x_prev[3, 0]
    return np.array([[1, 0, -v * np.sin(theta) * dt, np.cos(theta) * dt, 0],
                     [0, 1, v * np.cos(theta) * dt, np.sin(theta) * dt, 0],
                     [0, 0, 1, 0, dt],
                     [0, 0, 0, 1, 0],
                     [0, 0, 0, 0, 1]])


def gamma(x_prev: np.ndarray, dt: float) -> np.ndarray:
    """Input noise Jacobian.

    Args:
        x_prev: Previous state vector [x, y, theta, v, omega].
        dt: Time step in seconds.

    Returns:
        Input noise Jacobian matrix G (5x2).
    """
    theta = x_prev[2, 0]
    return np.array([[np.cos(theta) * dt**2 / 2, 0],
                     [np.sin(theta) * dt**2 / 2, 0],
                     [0, dt**2 / 2],
                     [dt, 0],
                     [0, dt]])


def process_noise(x_prev: np.ndarray, dt: float) -> np.ndarray:
    """Process noise covariance matrix Q = G S_a G^T.

    Args:
        x_prev: Previous state vector [x, y, theta, v, omega].
        dt: Time step in seconds.

    Returns:
        Process noise covariance matrix Q (5x5).
    """
    g = gamma(x_prev, dt)
    return g @ S_A @ g.T


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Heading theta (rotation about the vertical z axis) from a unit quaternion.

    Assumes a Z-up frame (set OptiTrack streaming / the driver to Z-up).

    Args:
        qx: Quaternion x component.
        qy: Quaternion y component.
        qz: Quaternion z component.
        qw: Quaternion w component.

    Returns:
        Yaw angle in radians, in [-pi, pi).
    """
    return float(np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy**2 + qz**2)))


def optitrack_to_z(
    px: float, py: float, qx: float, qy: float, qz: float, qw: float
) -> np.ndarray:
    """Build the OptiTrack measurement z = [x, y, theta].

    Args:
        px: Position x in metres.
        py: Position y in metres.
        qx: Quaternion x component.
        qy: Quaternion y component.
        qz: Quaternion z component.
        qw: Quaternion w component.

    Returns:
        Measurement vector [x, y, theta].
    """
    theta = wrap(quat_to_yaw(qx, qy, qz, qw) - YAW_OFFSET)
    return np.array([px, py, theta])


def ackermann_to_z(speed: float, steering_angle: float) -> np.ndarray:
    """Build the encoder measurement z = [v, omega] (bicycle model).

    omega = v * tan(steering angle) / wheelbase

    Args:
        speed: Forward speed in m/s.
        steering_angle: Front wheel steering angle in radians.

    Returns:
        Measurement vector [v, omega].
    """
    return np.array([speed, speed * np.tan(steering_angle) / WHEELBASE])


class SwachhbotLocalisation(Node):
    """ROS2 node responsible for robot localization.

    The node subscribes to the OptiTrack system and the encoder information,
    fuses them with an Extended Kalman Filter and periodically publishes the
    vehicle state (and the TF transform map -> base_link).

    Attributes:
        counter_ (int): Counts the number of timer callbacks.
        frequency_ (float): Timer period in seconds.
        optitrack_sub: Subscriber for OptiTrack rigid body messages.
        encoder_sub: Subscriber for Ackermann drive messages.
        localisation_pub: Publisher for the unified vehicle state.
        tf_broadcaster: Broadcaster for the map -> base_link transform.
        timer_: ROS2 timer used for periodic publishing.
        current_x (float): Most recent X coordinate from tracking.
        current_y (float): Most recent Y coordinate from tracking.
        current_velocity (float): Most recent forward speed from encoders.
        x (np.ndarray): EKF state estimate [x, y, theta, v, omega].
        P (np.ndarray): EKF state covariance (5x5).
    """

    def __init__(self) -> None:
        """Initialize the SwachhbotLocalisation node."""
        super().__init__("swachhbot_localisation")

        # ---------- Parameters ----------
        # empty name -> use the first rigid body in the message
        self.declare_parameter("rigid_body_name", "")
        self.declare_parameter("publish_tf", True)
        self.rigid_body_name: str = self.get_parameter("rigid_body_name").value
        self.publish_tf: bool = self.get_parameter("publish_tf").value

        # ---------- Subscribers ----------
        self.optitrack_sub = self.create_subscription(
            RigidBodies,
            "/pose_modelcars",
            self.optitrack_callback,
            10,
        )

        self.encoder_sub = self.create_subscription(
            AckermannDrive,
            "/ackermann_drive",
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
        self.x: np.ndarray = X0.copy()
        self.P: np.ndarray = P0.copy()
        self.t_last: float | None = None

        # ---------- Timer ----------
        self.counter_: int = 0
        self.frequency_: float = 0.05  # Executes at 20 Hz

        self.get_logger().info(f"Publishing every {self.frequency_} second(s).")

        self.timer_ = self.create_timer(
            self.frequency_,
            self.timerCallback,
        )

        self.get_logger().info("Localization node started.")

    # ---------- EKF steps ----------
    def now_sec(self) -> float:
        """Return the current ROS time in seconds."""
        return float(self.get_clock().now().nanoseconds * 1e-9)

    def predict(self, t: float) -> None:
        """Predict the state to time t.

        x_ = f(x),  P_ = Phi P Phi^T + Q

        Args:
            t: Time in seconds to predict to.
        """
        if self.t_last is None:
            self.t_last = t
            return
        dt = max(t - self.t_last, 0.0)
        self.t_last = t
        x_prev = self.x
        phi = phi_jacobian(x_prev, dt)
        self.x = dynamic_model(x_prev, dt)
        self.P = phi @ self.P @ phi.T + process_noise(x_prev, dt)

    def correct(self, sensor: str, z: np.ndarray) -> None:
        """Correct the state with a measurement of one of the SENSORS.

        Args:
            sensor: Key of the SENSORS table ("encoder" or "optitrack").
            z: Measurement vector.
        """
        h, r, angle_idx = SENSORS[sensor]
        innovation = np.asarray(z, dtype=float).reshape(-1, 1) - h @ self.x
        if angle_idx is not None:
            innovation[angle_idx, 0] = wrap(innovation[angle_idx, 0])  # no jump at +-pi
        s = h @ self.P @ h.T + r
        k = self.P @ h.T @ np.linalg.inv(s)
        self.x = self.x + k @ innovation
        self.x[2, 0] = wrap(self.x[2, 0])
        i_kh = np.eye(5) - k @ h
        self.P = i_kh @ self.P @ i_kh.T + k @ r @ k.T  # Joseph form

    # ---------- Callbacks ----------
    def optitrack_callback(self, msg: RigidBodies) -> None:
        """Handle OptiTrack rigid body pose messages.

        Args:
            msg: Message containing tracking positions of rigid bodies.
        """
        body = None
        for candidate in msg.rigidbodies:
            if not self.rigid_body_name or candidate.rigid_body_name == self.rigid_body_name:
                body = candidate
                break
        if body is None:
            return

        p, q = body.pose.position, body.pose.orientation
        self.current_x = p.x
        self.current_y = p.y

        self.predict(self.now_sec())
        self.correct("optitrack", optitrack_to_z(p.x, p.y, q.x, q.y, q.z, q.w))

        self.get_logger().debug(
            f"Received /pose_modelcars -> X: {self.current_x:.2f}, Y: {self.current_y:.2f}"
        )

    def encoder_callback(self, msg: AckermannDrive) -> None:
        """Handle vehicle drive and wheel encoder speed messages.

        Args:
            msg: Message containing vehicle speed and steering data.
        """
        self.current_velocity = msg.speed

        self.predict(self.now_sec())
        self.correct("encoder", ackermann_to_z(msg.speed, msg.steering_angle))

        self.get_logger().debug(
            f"Received /ackermann_drive -> Speed: {self.current_velocity:.2f}"
        )

    def timerCallback(self) -> None:
        """Publish the current localized robot state.

        This callback is executed periodically by the ROS timer. It predicts
        the EKF state to the current time and publishes it as Odometry.
        """
        self.predict(self.now_sec())
        x, y, theta, v, w = (float(val) for val in self.x.ravel())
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
        pose_cov[:2, :2] = self.P[:2, :2]
        pose_cov[5, 5] = self.P[2, 2]
        twist_cov = np.zeros((6, 6))
        twist_cov[0, 0] = self.P[3, 3]
        twist_cov[5, 5] = self.P[4, 4]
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
    """Start the SwachhbotLocalisation node.

    Args:
        args: Optional command-line arguments passed to ROS2.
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
