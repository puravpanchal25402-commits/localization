"""Localization module node for the SwachhBot project.

This module implements the ROS2 localization node. It subscribes to sensor
and motion topics and periodically publishes the estimated state of the robot.
"""

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDrive
from mocap4r2_msgs.msg import RigidBodies
from nav_msgs.msg import Odometry


class SwachhbotLocalisation(Node):
    """ROS2 node responsible for robot localization.

    The node subscribes to tracking systems and encoder information and 
    periodically publishes the vehicle state.

    Attributes:
        counter_ (int): Counts the number of timer callbacks.
        frequency_ (float): Timer period in seconds.
        optitrack_sub: Subscriber for OptiTrack rigid body messages.
        encoder_sub: Subscriber for Ackermann drive messages.
        localisation_pub: Publisher for the unified vehicle state.
        timer_: ROS2 timer used for periodic publishing.
        current_x (float): Most recent X coordinate from tracking.
        current_y (float): Most recent Y coordinate from tracking.
        current_velocity (float): Most recent forward speed from encoders.
    """

    def __init__(self) -> None:
        """Initialize the SwachhbotLocalisation node."""
        super().__init__("swachhbot_localisation")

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
            Odometry, 
            "/localization/vehicle_state", 
            10
        )

        # ---------- Internal States ----------
        self.current_x: float = 0.0
        self.current_y: float = 0.0
        self.current_velocity: float = 0.0

        # ---------- Timer ----------
        self.counter_: int = 0
        self.frequency_: float = 0.05  # Executes at 20 Hz

        self.get_logger().info(
            f"Publishing every {self.frequency_} second(s)."
        )

        self.timer_ = self.create_timer(
            self.frequency_,
            self.timerCallback,
        )

        self.get_logger().info("Localization node started.")

    def optitrack_callback(self, msg: RigidBodies) -> None:
        """Handle OptiTrack rigid body pose messages.

        Args:
            msg: Message containing tracking positions of rigid bodies.
        """
        # Fixed: Changed from msg.rigid_bodies to msg.rigidbodies
        if msg.rigidbodies:
            # Safely extract x and y positions from the tracking frame array
            self.current_x = msg.rigidbodies[0].pose.position.x
            self.current_y = msg.rigidbodies[0].pose.position.y
            
        self.get_logger().info(
            f"Received /pose_modelcars -> X: {self.current_x:.2f}, Y: {self.current_y:.2f}"
        )

    def encoder_callback(self, msg: AckermannDrive) -> None:
        """Handle vehicle drive and wheel encoder speed messages.

        Args:
            msg: Message containing vehicle speed and steering data.
        """
        self.current_velocity = msg.speed
        self.get_logger().info(f"Received /ackermann_drive -> Speed: {self.current_velocity:.2f}")

    def timerCallback(self) -> None:
        """Publish the current localized robot state.

        This callback is executed periodically by the ROS timer.
        It aggregates tracking inputs and publishes the calculated Odometry state.
        """
        state_msg = Odometry()
        
        # Populate header metadata
        state_msg.header.stamp = self.get_clock().now().to_msg()
        state_msg.header.frame_id = "map"
        state_msg.child_frame_id = "base_link"

        # Pass through position values
        state_msg.pose.pose.position.x = self.current_x
        state_msg.pose.pose.position.y = self.current_y

        # Pass through linear velocity values
        state_msg.twist.twist.linear.x = self.current_velocity

        # Publish data structure for Path Planning & HMI nodes
        self.localisation_pub.publish(state_msg)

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
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()