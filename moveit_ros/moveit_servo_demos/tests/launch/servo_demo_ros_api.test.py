import os
import threading
import time
import unittest

import launch
import launch_testing
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from moveit_msgs.srv import ServoCommandType
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

BASE_FRAME = "panda_link0"
TIP_FRAME = "panda_link8"

# The test commands this velocity along z of the base frame for this long.
TWIST_VELOCITY = 0.05  # [m/s]
TWIST_DURATION = 3.0  # [s]


def generate_test_description():
    demo_launch_file = os.path.join(
        get_package_share_directory("moveit_servo_demos"),
        "launch",
        "demo_ros_api.launch.py",
    )
    return launch.LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(demo_launch_file),
                launch_arguments={"rviz": "false"}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestServoNodeMovesTheArm(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("servo_demo_ros_api_test")
        self.tf_buffer = Buffer(cache_time=Duration(seconds=120.0))
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self.executor.spin)
        self.spin_thread.start()

    def tearDown(self):
        self.executor.shutdown()
        self.spin_thread.join()
        self.node.destroy_node()

    def wait_for_tip_height(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.tf_buffer.can_transform(BASE_FRAME, TIP_FRAME, Time()):
                return self.tip_height()
            time.sleep(0.05)
        self.fail(f"No transform from {BASE_FRAME} to {TIP_FRAME} within {timeout} s")

    def tip_height(self):
        transform = self.tf_buffer.lookup_transform(BASE_FRAME, TIP_FRAME, Time())
        return transform.transform.translation.z

    def test_twist_commands_move_the_arm(self):
        start = self.wait_for_tip_height(timeout=60.0)

        switch_command_type = self.node.create_client(
            ServoCommandType, "/servo_node/switch_command_type"
        )
        self.assertTrue(switch_command_type.wait_for_service(timeout_sec=60.0))
        response = switch_command_type.call(
            ServoCommandType.Request(command_type=ServoCommandType.Request.TWIST)
        )
        self.assertTrue(response.success)

        twist_publisher = self.node.create_publisher(
            TwistStamped, "/servo_node/delta_twist_cmds", 10
        )
        twist = TwistStamped()
        twist.header.frame_id = BASE_FRAME
        twist.twist.linear.z = TWIST_VELOCITY
        end = time.monotonic() + TWIST_DURATION
        while time.monotonic() < end:
            twist.header.stamp = self.node.get_clock().now().to_msg()
            twist_publisher.publish(twist)
            time.sleep(0.02)

        # let servo stop the arm after the last command
        time.sleep(1.0)
        climbed = self.tip_height() - start

        # Servo ramps up and a loaded machine starts late, hence the wide lower bound.
        nominal = TWIST_VELOCITY * TWIST_DURATION
        moved = f"servo_node moved the tip {climbed:.3f} m up"
        self.assertGreaterEqual(climbed, 0.3 * nominal, moved)
        self.assertLessEqual(climbed, 1.2 * nominal, moved)
        self.node.get_logger().info(moved)
