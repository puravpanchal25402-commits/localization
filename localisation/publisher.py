import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class LocalisationPublisher(Node):
    def __init__(self):
        super().__init__('localisation_publisher_node')
        # Publisher to 'localisation_data' topic
        self.publisher_ = self.create_publisher(String, 'localisation_data', 10)

        # Timer to publish every 1.0 second
        timer_period = 1.0
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        msg = String()

        # Simulate coordinates changing over time
        x_position = self.i * 0.5  # Moves 0.5 meters every second
        y_position = 1.2           # Staying on a fixed line

        # Format the message to look like a real position log
        msg.data = f'Robot Pose -> X: {x_position:.1f}m, Y: {y_position:.1f}m (Seq: {self.i})'

        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')
        self.i += 1

def main(args=None):
    rclpy.init(args=args)
    node = LocalisationPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
