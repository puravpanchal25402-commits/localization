import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64
from nav_msgs.msg import Odometry

from localisation.publisher import SwachhbotLocalisation


@pytest.fixture(scope="session", autouse=True)
def rclpy_init_shutdown():
    """Initialize and shutdown rclpy for the entire test session."""
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node():
    """Create a fresh localization node instance for each test."""
    test_node = SwachhbotLocalisation()
    yield test_node
    test_node.destroy_node()


def test_node_initialization(node):
    """Test that sub/pub dependencies and internal states start at zero."""
    assert node.get_name() == "swachhbot_localisation"
    assert node.optitrack_sub is not None
    assert node.encoder_sub is not None
    assert node.localisation_pub is not None
    
    # Defaults should start at 0.0
    assert node.current_x == 0.0
    assert node.current_y == 0.0
    assert node.current_velocity == 0.0


def test_encoder_callback_updates_velocity(node):
    """Test encoder callback updates the tracking state variable."""
    mock_msg = Float64()
    mock_msg.data = 3.45  # 3.45 m/s

    node.encoder_callback(mock_msg)
    assert node.current_velocity == 3.45


def test_optitrack_callback_updates_position_and_publishes(node):
    """Test that an incoming optitrack position updates state and pushes to outputs."""
    mock_pose = PoseStamped()
    mock_pose.pose.position.x = 12.5
    mock_pose.pose.position.y = -4.2

    # Mock the publisher to capture what gets broadcasted
    published_messages = []
    def mock_publish(msg):
        published_messages.append(msg)
    node.localisation_pub.publish = mock_publish

    # Set mock encoder speed ahead of time
    node.current_velocity = 1.2

    # Execute callback
    node.optitrack_callback(mock_pose)

    # Verify state variables changed
    assert node.current_x == 12.5
    assert node.current_y == -4.2

    # Verify message packaging integrity
    assert len(published_messages) == 1
    out_msg = published_messages[0]
    assert out_msg.pose.pose.position.x == 12.5
    assert out_msg.pose.pose.position.y == -4.2
    assert out_msg.twist.twist.linear.x == 1.2
