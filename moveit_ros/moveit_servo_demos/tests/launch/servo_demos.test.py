import math
import os
import threading
import time
import unittest

import launch
import launch_testing
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.events.process import ProcessExited
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

BASE_FRAME = "panda_link0"
TIP_FRAME = "panda_link8"

# What each demo does to the tip frame, as (minimum, maximum) of the distance it travels [m] and
# of the angle it turns [rad]. demo_joint_jog and demo_twist command a velocity for a fixed wall
# time, so a loaded machine completes fewer servo cycles and moves less: their minimum is well
# below the nominal motion. demo_pose runs until it reaches its target.
EXPECTED_MOTION = {
    # panda_joint7 at 0.4 rad/s for 4 s: turns the tip in place
    "demo_joint_jog": {"distance": (0.0, 0.01), "angle": (0.5, 1.7)},
    # 0.05 m/s along z and 0.4 rad/s around z for 5 s
    "demo_twist": {"distance": (0.08, 0.27), "angle": (0.6, 2.1)},
    # 0.1 m along z and a quarter of pi around z
    "demo_pose": {"distance": (0.08, 0.12), "angle": (0.68, 0.89)},
}

# The tip counts as at rest when it moves less than this between two transforms
# stamped at least REST_TIME apart.
REST_DISTANCE = 1e-4  # [m]
REST_ANGLE = 1e-3  # [rad]
REST_TIME = Duration(seconds=0.5)


def motion(start, end):
    """Return the distance [m] and the angle [rad] between two transforms."""
    distance = math.dist(
        (start.translation.x, start.translation.y, start.translation.z),
        (end.translation.x, end.translation.y, end.translation.z),
    )
    dot = sum(
        getattr(start.rotation, axis) * getattr(end.rotation, axis) for axis in "xyzw"
    )
    return distance, 2.0 * math.acos(min(1.0, abs(dot)))


def at_rest(start, end):
    distance, angle = motion(start, end)
    return distance < REST_DISTANCE and angle < REST_ANGLE


@launch_testing.parametrize("demo", list(EXPECTED_MOTION))
def generate_test_description(demo):
    demo_launch_file = os.path.join(
        get_package_share_directory("moveit_servo_demos"),
        "launch",
        f"{demo}.launch.py",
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


class TestDemoMovesTheArm(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("servo_demos_test")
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

    def wait_for_tip_pose(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.tf_buffer.can_transform(BASE_FRAME, TIP_FRAME, Time()):
                return self.tip_pose()
            time.sleep(0.05)
        self.fail(f"No transform from {BASE_FRAME} to {TIP_FRAME} within {timeout} s")

    def tip_transform(self):
        return self.tf_buffer.lookup_transform(BASE_FRAME, TIP_FRAME, Time())

    def tip_pose(self):
        return self.tip_transform().transform

    def wait_for_tip_to_rest(self, timeout):
        """Return the tip pose once two transforms stamped after this call, REST_TIME apart, agree."""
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
                if at_rest(reference.transform, current.transform):
                    return current.transform
                reference = current
            time.sleep(0.1)
        self.fail(f"The tip did not come to rest within {timeout} s")

    @staticmethod
    def has_exited(proc_info, process):
        try:
            return isinstance(proc_info[process], ProcessExited)
        except KeyError:
            return False

    def test_demo_moves_the_arm(self, proc_info, demo):
        # The demo waits 3 s before it sends its first command, so this is the initial pose,
        # unless the test saw its first transform so late that the arm already moves or the
        # demo is already over.
        start = self.wait_for_tip_pose(timeout=60.0)
        time.sleep(0.5)
        self.assertTrue(
            at_rest(start, self.tip_pose()) and not self.has_exited(proc_info, demo),
            f"{demo} moved the arm before the test recorded the initial pose",
        )

        proc_info.assertWaitForShutdown(process=demo, timeout=60.0)
        launch_testing.asserts.assertExitCodes(proc_info, process=demo)

        # The controller may still be on the last trajectory point when the demo exits.
        end = self.wait_for_tip_to_rest(timeout=10.0)
        distance, angle = motion(start, end)

        expected = EXPECTED_MOTION[demo]
        moved = f"{demo} moved the tip {distance:.3f} m and turned it {angle:.3f} rad"
        self.assertGreaterEqual(distance, expected["distance"][0], moved)
        self.assertLessEqual(distance, expected["distance"][1], moved)
        self.assertGreaterEqual(angle, expected["angle"][0], moved)
        self.assertLessEqual(angle, expected["angle"][1], moved)
        self.node.get_logger().info(moved)
