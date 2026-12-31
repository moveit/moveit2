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

# The test commands this velocity along z of the base frame until the tip has climbed this far.
TWIST_VELOCITY = 0.05  # [m/s]
CLIMB = 0.05  # [m]
# Ten times as long as the climb takes at the commanded velocity.
CLIMB_TIMEOUT = 10.0  # [s]

# The tip counts as at rest when its height changes less than this between two transforms
# stamped at least REST_TIME apart.
REST_DISTANCE = 1e-4  # [m]
REST_TIME = Duration(seconds=0.5)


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

    def tip_transform(self):
        return self.tf_buffer.lookup_transform(BASE_FRAME, TIP_FRAME, Time())

    def tip_height(self):
        return self.tip_transform().transform.translation.z

    def wait_for_tip_to_rest(self, timeout):
        """Return the tip height once two transforms stamped after this call, REST_TIME apart, agree."""
        called = self.node.get_clock().now()
        end = time.monotonic() + timeout
        reference = None
        while time.monotonic() < end:
            current = self.tip_transform()
            stamp = Time.from_msg(current.header.stamp)
            if reference is None:
                if stamp > called:
                    reference = current
            elif stamp - Time.from_msg(reference.header.stamp) >= REST_TIME:
                height = current.transform.translation.z
                if abs(height - reference.transform.translation.z) < REST_DISTANCE:
                    return height
                reference = current
            time.sleep(0.1)
        self.fail(f"The tip did not come to rest within {timeout} s")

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
        give_up = time.monotonic() + CLIMB_TIMEOUT
        while self.tip_height() - start < CLIMB:
            if time.monotonic() > give_up:
                self.fail(
                    f"servo_node moved the tip only {self.tip_height() - start:.3f} m"
                    f" up in {CLIMB_TIMEOUT} s"
                )
            twist.header.stamp = self.node.get_clock().now().to_msg()
            twist_publisher.publish(twist)
            time.sleep(0.02)

        # Servo stops the arm once the commands stop arriving.
        climbed = self.wait_for_tip_to_rest(timeout=10.0) - start
        moved = f"servo_node moved the tip {climbed:.3f} m up"
        self.assertLess(climbed, 2.0 * CLIMB, moved)
        self.node.get_logger().info(moved)
