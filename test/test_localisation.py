"""
Unit tests for the SwachhbotLocalisation ROS2 node.

These tests verify that the SwachhbotLocalisation initializes correctly,
handles subscriber callbacks, publishes the expected messages, and
updates its internal state correctly.
"""

import time
from collections.abc import Generator

import pytest
import rclpy
from ackermann_msgs.msg import AckermannDrive  # Synchronized with encoder type
from mocap4r2_msgs.msg import RigidBodies, RigidBody  # Tracked object types
from nav_msgs.msg import Odometry  # Final output type
from rclpy.node import Node

from localisation.localisation_node import SwachhbotLocalisation


@pytest.fixture(scope="module", autouse=True)
def ros_context() -> Generator[None, None, None]:
    """Initialize the global ROS 2 context once for all tests in this file."""
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node() -> Generator[SwachhbotLocalisation, None, None]:
    """
    Create a fresh SwachhbotLocalisation instance for each test.

    Yields
    ------
    SwachhbotLocalisation
        A newly created localization module node.

    """
    test_node = SwachhbotLocalisation()
    yield test_node
    test_node.destroy_node()


def test_node_initialization(node: SwachhbotLocalisation) -> None:
    """
    Verify that the SwachhbotLocalisation initializes correctly.

    Checks that:
        * The node name is correct.
        * Subscribers and publishers are created.
    """
    print("Node Name:", node.get_name())

    assert node.get_name() == "swachhbot_localisation"

    # Synchronized with true node attributes
    assert node.optitrack_sub is not None
    assert node.encoder_sub is not None
    assert node.localisation_pub is not None


def test_optitrack_callback_with_valid_data(node: SwachhbotLocalisation) -> None:
    """Verify that the OptiTrack subscriber callback accepts a position message."""
    mock_msg = RigidBodies()
    body = RigidBody()
    body.rigid_body_name = "5"
    body.pose.position.x = 1.5
    body.pose.position.y = 2.5
    mock_msg.rigidbodies = [body]

    node.optitrack_callback(mock_msg)

    assert node.current_x == 1.5
    assert node.current_y == 2.5


def test_encoder_callback_with_valid_value(node: SwachhbotLocalisation) -> None:
    """Verify that the wheel encoder callback accepts an AckermannDrive message."""
    mock_msg = AckermannDrive()
    mock_msg.speed = 0.5

    node.encoder_callback(mock_msg)

    assert node.current_velocity == 0.5


def test_timer_callback_publishes_localization_topic(
    node: SwachhbotLocalisation,
) -> None:
    """Verify that the internal update cycle publishes the calculated pose."""
    published_messages: dict[str, list[Odometry]] = {
        "localized_pose": [],
    }

    # Intercept the exact publisher call attribute
    node.localisation_pub.publish = lambda msg: published_messages[  # type: ignore[method-assign]
        "localized_pose"
    ].append(msg)

    node.timerCallback()

    assert len(published_messages["localized_pose"]) == 1


def test_optitrack_input_gives_localized_pose_output() -> None:
    """Verify that publishing input data results in a calculated output pose."""
    localization_node = SwachhbotLocalisation()
    helper_node = Node("test_helper_node")

    # Setup matching publishers and subscribers using real system topic strings
    optitrack_pub = helper_node.create_publisher(
        RigidBodies,
        "/pose_modelcars",
        10,
    )

    received: list[Odometry] = []

    helper_node.create_subscription(
        Odometry,
        "/localization/vehicle_state",
        lambda msg: received.append(msg),
        10,
    )

    time.sleep(0.5)

    # Publish mock message containing valid framework items
    mock_msg = RigidBodies()
    body = RigidBody()
    body.rigid_body_name = "5"
    body.pose.position.x = 2.0
    body.pose.position.y = 3.0
    mock_msg.rigidbodies = [body]

    optitrack_pub.publish(mock_msg)

    timeout = time.time() + 3.0

    # Spin both nodes alternately to exchange messages over ROS2 topics
    while not received and time.time() < timeout:
        rclpy.spin_once(localization_node, timeout_sec=0.1)
        rclpy.spin_once(helper_node, timeout_sec=0.1)

    localization_node.destroy_node()
    helper_node.destroy_node()

    assert received, "Timed out waiting for localized_pose message"
