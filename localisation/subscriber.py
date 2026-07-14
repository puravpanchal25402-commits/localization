import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class LocalisationSubscriber(Node):
    def __init__(self):
        super().__init__('localisation_subscriber_node')
        # Subscribe to 'localisation_data' topic
        self.subscription = self.create_subscription(
            String,
            'localisation_data',
            self.listener_callback,
            10)
        self.subscription  # Prevent unused variable warning

    def listener_callback(self, msg):
        self.get_logger().info(f'Current Position: "{msg.data}"')

def main(args=None):
    rclpy.init(args=args)
    node = LocalisationSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
