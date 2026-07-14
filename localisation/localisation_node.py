import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

class SwachhbotLocalisation(Node):

    def __init__(self):
        super().__init__("swachhbot_localisation")

        # 1. Subscriptions (Inputs)
        self.optitrack_sub = self.create_subscription(
            PoseStamped,
            "/optitrack/pose",
            self.optitrack_callback,
            10,
        )

        self.encoder_sub = self.create_subscription(
            Float64,
            "/wheel_encoder/velocity",
            self.encoder_callback,
            10,
        )

        # 2. Publishers (Outputs to Path Planning & HMI)
        self.localisation_pub = self.create_publisher(
            Odometry,
            "/localisation/state",
            10,
        )

        # Internal State Variables
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_velocity = 0.0

    def optitrack_callback(self, msg):
        """Callback to handle vehicle position coordinates from OptiTrack."""
        self.current_x = msg.pose.position.x
        self.current_y = msg.pose.position.y
        
        # Trigger an updated state broadcast whenever position refreshes
        self.publish_localisation_state()

    def encoder_callback(self, msg):
        """Callback to handle raw speed input from wheel encoders."""
        self.current_velocity = msg.data

    def publish_localisation_state(self):
        """Bundles position and velocity into an Odometry message and publishes."""
        state_msg = Odometry()
        
        # Add timestamp metadata
        state_msg.header.stamp = self.get_clock().now().to_msg()
        state_msg.header.frame_id = "map"
        state_msg.child_frame_id = "base_link"

        # Populate Position (x, y)
        state_msg.pose.pose.position.x = self.current_x
        state_msg.pose.pose.position.y = self.current_y

        # Populate Velocity (m/s)
        state_msg.twist.twist.linear.x = self.current_velocity

        # Publish unified data structure
        self.localisation_pub.publish(state_msg)

        self.get_logger().info(
            f"State Broadcast -> X: {self.current_x:.2f}m, "
            f"Y: {self.current_y:.2f}m, "
            f"Vel: {self.current_velocity:.2f} m/s"
        )


def main(args=None):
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
