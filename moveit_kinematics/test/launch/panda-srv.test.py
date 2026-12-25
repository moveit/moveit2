import os
import sys
import unittest

import launch_testing
import numpy as np
import pytest
import rclpy
import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_testing.util import KeepAliveProc
from moveit_configs_utils import MoveItConfigsBuilder

from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetPositionIK

HERE = os.path.dirname(os.path.realpath(__file__))


def _locate(name, installed_subdir):
    """Find a test file next to the launch file in the source tree or in the install space."""
    candidates = [os.path.join(HERE, "..", installed_subdir, name)]
    try:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory("moveit_kinematics")
        candidates.append(os.path.join(share, installed_subdir, name))
    except Exception:
        pass
    for candidate in candidates:
        if os.path.isfile(candidate):
            return os.path.normpath(candidate)
    raise FileNotFoundError(name)


BRIDGE = _locate("srv_ik_bridge.py", "")
CONFIG = _locate("panda-srv-test.yaml", "config")
SERVICE = "/srv_ik"

with open(CONFIG) as config_file:
    TEST_CONFIG = yaml.safe_load(config_file)


@pytest.mark.rostest
def generate_test_description():
    moveit_configs = MoveItConfigsBuilder("moveit_resources_panda").to_dict()

    srv_ik_bridge = ExecuteProcess(
        cmd=[
            sys.executable,
            BRIDGE,
            "--ros-args",
            "-p",
            "service_name:=" + SERVICE,
            "-p",
            "base_link:=" + TEST_CONFIG["root_link"],
            "-p",
            "tip_link:=" + TEST_CONFIG["tip_link"],
            "-p",
            "robot_description:=" + moveit_configs["robot_description"],
        ],
        output="screen",
    )

    return (
        LaunchDescription(
            [
                srv_ik_bridge,
                KeepAliveProc(),
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"srv_ik_bridge": srv_ik_bridge},
    )


def quaternion_from_rotation(r):
    t = np.trace(r)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k]) * 2
        q = [0.0, 0.0, 0.0]
        q[i] = 0.25 * s
        q[j] = (r[j, i] + r[i, j]) / s
        q[k] = (r[k, i] + r[i, k]) / s
        x, y, z = q
        w = (r[k, j] - r[j, k]) / s
    return x, y, z, w


class TestSrvKinematicsPluginService(unittest.TestCase):
    """Check the GetPositionIK service that srv_kinematics_plugin/SrvKinematicsPlugin calls.

    The test talks to the service directly instead of loading the plugin through
    test_kinematics_plugin, because SrvKinematicsPlugin::getPositionFK() is not
    implemented and that binary calls getPositionFK() in every test.
    """

    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, os.path.dirname(BRIDGE))
        import srv_ik_bridge

        rclpy.init()
        cls.node = rclpy.create_node("panda_srv_test")
        cls.client = cls.node.create_client(GetPositionIK, SERVICE)
        assert cls.client.wait_for_service(timeout_sec=30.0), SERVICE + " not available"
        urdf = MoveItConfigsBuilder("moveit_resources_panda").to_dict()[
            "robot_description"
        ]
        cls.chain = srv_ik_bridge.Chain(
            urdf, TEST_CONFIG["root_link"], TEST_CONFIG["tip_link"]
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def call_ik(
        self, position, rotation, link=None, seed=None, frame=None, quaternion=None
    ):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = TEST_CONFIG["group"]
        ik.ik_link_name = TEST_CONFIG["tip_link"] if link is None else link
        ik.pose_stamped.header.frame_id = (
            TEST_CONFIG["root_link"] if frame is None else frame
        )
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, position)
        if quaternion is None:
            quaternion = quaternion_from_rotation(rotation)
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ) = map(float, quaternion)
        ik.pose_stamped.pose = pose
        ik.timeout.nanosec = 200000000
        if seed is not None:
            ik.robot_state.joint_state.name = list(self.chain.joint_names)
            ik.robot_state.joint_state.position = [float(v) for v in seed]
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.done(), "GetPositionIK call timed out")
        return future.result()

    def test_fk_matches_independent_references(self):
        """Chain.fk must reproduce reference poses computed independently of Chain.fk.

        The references in panda-srv-test.yaml were computed from the URDF with
        pytransform3d, so a systematic FK error cannot cancel out the way it
        would in the IK round-trip checks below.
        """
        for reference in TEST_CONFIG["fk_references"]:
            position, rotation = self.chain.fk(
                np.array(reference["joints"], dtype=float)
            )
            expected_position = np.array(reference["position"])
            expected_quaternion = np.array(reference["orientation_xyzw"])
            self.assertLess(np.linalg.norm(position - expected_position), 1e-6)
            quaternion = np.array(quaternion_from_rotation(rotation))
            # q and -q describe the same rotation; compare components up to sign
            difference = min(
                np.linalg.norm(quaternion - expected_quaternion),
                np.linalg.norm(quaternion + expected_quaternion),
            )
            self.assertLess(difference, 1e-6)

    def test_reachable_poses(self):
        for target in TEST_CONFIG["ik_targets"]:
            position, rotation = self.chain.fk(np.array(target, dtype=float))
            response = self.call_ik(position, rotation, seed=target)
            self.assertEqual(
                response.error_code.val, 1, "expected SUCCESS for " + str(target)
            )
            solution = dict(
                zip(
                    response.solution.joint_state.name,
                    response.solution.joint_state.position,
                )
            )
            q = np.array([solution[name] for name in self.chain.joint_names])
            for i, name in enumerate(self.chain.joint_names):
                self.assertGreaterEqual(q[i], self.chain.lower[i] - 1e-6, name)
                self.assertLessEqual(q[i], self.chain.upper[i] + 1e-6, name)
            solved_position, solved_rotation = self.chain.fk(q)
            self.assertLess(np.linalg.norm(solved_position - position), 1e-4)
            angle = np.arccos(
                np.clip((np.trace(solved_rotation.T @ rotation) - 1.0) / 2.0, -1.0, 1.0)
            )
            self.assertLess(angle, 1e-3)

    def test_unreachable_pose(self):
        response = self.call_ik([5.0, 5.0, 5.0], np.eye(3))
        self.assertEqual(response.error_code.val, -31, "expected NO_IK_SOLUTION")

    def test_unknown_link(self):
        position, rotation = self.chain.fk(
            np.array(TEST_CONFIG["ik_targets"][0], dtype=float)
        )
        response = self.call_ik(position, rotation, link="not_a_link")
        self.assertEqual(response.error_code.val, -18, "expected INVALID_LINK_NAME")

    def test_unknown_frame(self):
        position, rotation = self.chain.fk(
            np.array(TEST_CONFIG["ik_targets"][0], dtype=float)
        )
        response = self.call_ik(position, rotation, frame="not_a_frame")
        self.assertEqual(
            response.error_code.val, -21, "expected FRAME_TRANSFORM_FAILURE"
        )

    def test_non_finite_position(self):
        position, rotation = self.chain.fk(
            np.array(TEST_CONFIG["ik_targets"][0], dtype=float)
        )
        response = self.call_ik([float("nan"), position[1], position[2]], rotation)
        self.assertEqual(response.error_code.val, -27, "expected GOAL_STATE_INVALID")

    def test_zero_norm_quaternion(self):
        position, rotation = self.chain.fk(
            np.array(TEST_CONFIG["ik_targets"][0], dtype=float)
        )
        response = self.call_ik(position, rotation, quaternion=[0.0, 0.0, 0.0, 0.0])
        self.assertEqual(response.error_code.val, -27, "expected GOAL_STATE_INVALID")


@launch_testing.post_shutdown_test()
class TestOutcome(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        # The bridge is stopped with SIGINT/SIGTERM when the launch shuts down.
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15, 130, 143]
        )
