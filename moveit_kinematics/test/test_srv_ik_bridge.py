"""Unit tests for srv_ik_bridge.py that need neither ROS 2 nor a robot model package.

They cover the request validation, mimic-joint handling (Jacobian multiplier,
chained resolution, limit intersection) and the solver of the standalone
GetPositionIK service used by the panda-srv launch test.
"""

import os
import sys
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import srv_ik_bridge
from srv_ik_bridge import Chain, IKService, quat_xyzw_to_matrix, solve_ik


def _urdf(joints, links):
    return "<robot name='test'>{}{}</robot>".format(
        "".join(f"<link name='{name}'/>" for name in links), "".join(joints)
    )


def _joint(
    name,
    parent,
    child,
    jtype="prismatic",
    xyz="0 0 0",
    rpy="0 0 0",
    axis="0 0 1",
    lower=-10.0,
    upper=10.0,
    mimic=None,
):
    limit = (
        ""
        if jtype in ("fixed", "continuous")
        else f"<limit lower='{lower}' upper='{upper}' effort='1' velocity='1'/>"
    )
    mimic_tag = (
        ""
        if mimic is None
        else "<mimic joint='{}' multiplier='{}' offset='{}'/>".format(*mimic)
    )
    return (
        f"<joint name='{name}' type='{jtype}'>"
        f"<parent link='{parent}'/><child link='{child}'/>"
        f"<origin xyz='{xyz}' rpy='{rpy}'/><axis xyz='{axis}'/>{limit}{mimic_tag}</joint>"
    )


# Planar 2R arm in the x-y plane with unit link lengths:
# tip = [cos q1 + cos(q1+q2), sin q1 + sin(q1+q2), 0], yaw = q1 + q2.
PLANAR_2R = _urdf(
    [
        _joint("j1", "base", "l1", jtype="revolute", lower=-3.1, upper=3.1),
        _joint("j2", "l1", "l2", jtype="revolute", xyz="1 0 0", lower=-3.1, upper=3.1),
        _joint("jt", "l2", "tip", jtype="fixed", xyz="1 0 0"),
    ],
    ["base", "l1", "l2", "tip"],
)

# One independent prismatic joint jA in [-1, 1] plus jB = 2 * jA + 0.5 in [-0.5, 0.5],
# both along z, so tip z = 3 * jA + 0.5 and the mimic limits imply jA in [-0.5, 0].
MIMIC_PRISMATIC = _urdf(
    [
        _joint("jA", "base", "l1", lower=-1.0, upper=1.0),
        _joint("jB", "l1", "l2", lower=-0.5, upper=0.5, mimic=("jA", 2.0, 0.5)),
        _joint("jt", "l2", "tip", jtype="fixed"),
    ],
    ["base", "l1", "l2", "tip"],
)


class TestChainMimic(unittest.TestCase):
    def test_mimic_value_in_fk(self):
        chain = Chain(MIMIC_PRISMATIC, "base", "tip")
        self.assertEqual(chain.joint_names, ["jA"])
        position, rotation = chain.fk(np.array([-0.2]))
        # z = q + (2 q + 0.5) = 3 q + 0.5
        np.testing.assert_allclose(position, [0.0, 0.0, -0.1], atol=1e-12)
        np.testing.assert_allclose(rotation, np.eye(3), atol=1e-12)

    def test_mimic_limits_tighten_source_bounds(self):
        chain = Chain(MIMIC_PRISMATIC, "base", "tip")
        np.testing.assert_allclose(chain.lower, [-0.5], atol=1e-12)
        np.testing.assert_allclose(chain.upper, [0.0], atol=1e-12)

    def test_negative_multiplier_limits(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", lower=-1.0, upper=1.0),
                _joint(
                    "jB", "l1", "l2", lower=-0.4, upper=0.8, mimic=("jA", -2.0, 0.0)
                ),
                _joint("jt", "l2", "tip", jtype="fixed"),
            ],
            ["base", "l1", "l2", "tip"],
        )
        chain = Chain(urdf, "base", "tip")
        # -2 q in [-0.4, 0.8]  =>  q in [-0.4, 0.2]
        np.testing.assert_allclose(chain.lower, [-0.4], atol=1e-12)
        np.testing.assert_allclose(chain.upper, [0.2], atol=1e-12)

    def test_inconsistent_mimic_limits_rejected(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", lower=0.0, upper=1.0),
                _joint("jB", "l1", "l2", lower=0.0, upper=1.0, mimic=("jA", 1.0, 10.0)),
                _joint("jt", "l2", "tip", jtype="fixed"),
            ],
            ["base", "l1", "l2", "tip"],
        )
        with self.assertRaisesRegex(ValueError, "inconsistent joint limits"):
            Chain(urdf, "base", "tip")

    def test_zero_multiplier_outside_limits_rejected(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", lower=0.0, upper=1.0),
                _joint("jB", "l1", "l2", lower=0.0, upper=1.0, mimic=("jA", 0.0, 5.0)),
                _joint("jt", "l2", "tip", jtype="fixed"),
            ],
            ["base", "l1", "l2", "tip"],
        )
        with self.assertRaisesRegex(ValueError, "outside its limits"):
            Chain(urdf, "base", "tip")

    def test_zero_multiplier_inside_limits_accepted(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", lower=0.0, upper=1.0),
                _joint("jB", "l1", "l2", lower=0.0, upper=1.0, mimic=("jA", 0.0, 0.5)),
                _joint("jt", "l2", "tip", jtype="fixed"),
            ],
            ["base", "l1", "l2", "tip"],
        )
        chain = Chain(urdf, "base", "tip")
        np.testing.assert_allclose(chain.lower, [0.0], atol=1e-12)
        np.testing.assert_allclose(chain.upper, [1.0], atol=1e-12)
        position, _ = chain.fk(np.array([0.25]))
        np.testing.assert_allclose(position, [0.0, 0.0, 0.75], atol=1e-12)

    def test_chained_mimic_accumulates_multiplier_and_offset(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", lower=-1.0, upper=1.0),
                _joint("jB", "l1", "l2", mimic=("jA", 2.0, 0.1)),
                _joint("jC", "l2", "l3", mimic=("jB", 3.0, -0.2)),
                _joint("jt", "l3", "tip", jtype="fixed"),
            ],
            ["base", "l1", "l2", "l3", "tip"],
        )
        chain = Chain(urdf, "base", "tip")
        # jC = 3 * jB - 0.2 = 3 * (2 * jA + 0.1) - 0.2 = 6 * jA + 0.1
        np.testing.assert_allclose(chain._mimic["jB"], (0, 2.0, 0.1), atol=1e-12)
        np.testing.assert_allclose(chain._mimic["jC"], (0, 6.0, 0.1), atol=1e-12)
        position, _ = chain.fk(np.array([0.2]))
        # z = q + (2 q + 0.1) + (6 q + 0.1) = 9 q + 0.2
        np.testing.assert_allclose(position, [0.0, 0.0, 2.0], atol=1e-12)

    def test_unknown_mimic_source_rejected(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", lower=-1.0, upper=1.0),
                _joint("jB", "l1", "tip", mimic=("nonexistent", 1.0, 0.0)),
            ],
            ["base", "l1", "tip"],
        )
        with self.assertRaisesRegex(ValueError, "unknown joint"):
            Chain(urdf, "base", "tip")

    def test_mimic_source_outside_chain_rejected(self):
        urdf = _urdf(
            [
                _joint("jX", "base", "lx", lower=-1.0, upper=1.0),
                _joint("jA", "base", "l1", lower=-1.0, upper=1.0),
                _joint("jB", "l1", "tip", mimic=("jX", 1.0, 0.0)),
            ],
            ["base", "lx", "l1", "tip"],
        )
        with self.assertRaisesRegex(ValueError, "not an independent chain joint"):
            Chain(urdf, "base", "tip")

    def test_mimic_cycle_rejected(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", mimic=("jB", 1.0, 0.0)),
                _joint("jB", "l1", "tip", mimic=("jA", 1.0, 0.0)),
            ],
            ["base", "l1", "tip"],
        )
        with self.assertRaisesRegex(ValueError, "mimic cycle"):
            Chain(urdf, "base", "tip")


class TestJacobian(unittest.TestCase):
    def _check_jacobian_against_finite_differences(self, chain, q):
        _, _, jac = chain.fk(q, jacobian=True)
        h = 1e-7
        for i in range(chain.dof):
            dq = np.zeros(chain.dof)
            dq[i] = h
            pos_plus, rot_plus = chain.fk(q + dq)
            pos_minus, rot_minus = chain.fk(q - dq)
            linear = (pos_plus - pos_minus) / (2 * h)
            _, rot = chain.fk(q)
            skew = (rot_plus - rot_minus) / (2 * h) @ rot.T
            angular = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
            np.testing.assert_allclose(jac[:3, i], linear, atol=1e-5)
            np.testing.assert_allclose(jac[3:, i], angular, atol=1e-5)

    def test_jacobian_matches_fk_with_revolute_mimic(self):
        # j2 = -2 * j1 + 0.1: without the multiplier in the Jacobian the sign
        # and magnitude of the j1 column are wrong and this comparison fails.
        urdf = _urdf(
            [
                _joint("j1", "base", "l1", jtype="revolute", lower=-3.1, upper=3.1),
                _joint(
                    "j2",
                    "l1",
                    "l2",
                    jtype="revolute",
                    xyz="1 0 0",
                    lower=-6.3,
                    upper=6.3,
                    mimic=("j1", -2.0, 0.1),
                ),
                _joint(
                    "j3",
                    "l2",
                    "l3",
                    jtype="revolute",
                    xyz="1 0 0",
                    axis="0 1 0",
                    lower=-3.1,
                    upper=3.1,
                ),
                _joint("jt", "l3", "tip", jtype="fixed", xyz="0.5 0 0"),
            ],
            ["base", "l1", "l2", "l3", "tip"],
        )
        chain = Chain(urdf, "base", "tip")
        self._check_jacobian_against_finite_differences(chain, np.array([0.3, -0.7]))

    def test_jacobian_matches_fk_with_prismatic_mimic(self):
        urdf = _urdf(
            [
                _joint("jA", "base", "l1", lower=-1.0, upper=1.0),
                _joint(
                    "jB",
                    "l1",
                    "l2",
                    axis="1 0 0",
                    lower=-5.0,
                    upper=5.0,
                    mimic=("jA", -3.0, 0.2),
                ),
                _joint("j2", "l2", "l3", jtype="revolute", lower=-3.1, upper=3.1),
                _joint("jt", "l3", "tip", jtype="fixed", xyz="1 0 0"),
            ],
            ["base", "l1", "l2", "l3", "tip"],
        )
        chain = Chain(urdf, "base", "tip")
        self._check_jacobian_against_finite_differences(chain, np.array([0.4, 0.6]))


class TestQuaternion(unittest.TestCase):
    def test_zero_norm_quaternion_rejected(self):
        with self.assertRaisesRegex(ValueError, "quaternion"):
            quat_xyzw_to_matrix([0.0, 0.0, 0.0, 0.0])

    def test_non_finite_quaternion_rejected(self):
        with self.assertRaisesRegex(ValueError, "quaternion"):
            quat_xyzw_to_matrix([np.nan, 0.0, 0.0, 1.0])

    def test_unnormalized_quaternion_accepted(self):
        np.testing.assert_allclose(
            quat_xyzw_to_matrix([0.0, 0.0, 0.0, 2.0]), np.eye(3), atol=1e-12
        )


class TestSolver(unittest.TestCase):
    def test_solution_respects_mimic_limits(self):
        chain = Chain(MIMIC_PRISMATIC, "base", "tip")
        # Reachable with jA = -0.2, inside the mimic-tightened bounds [-0.5, 0].
        ok, q, _, _ = solve_ik(
            chain, np.array([0.0, 0.0, -0.1]), np.eye(3), timeout=2.0
        )
        self.assertTrue(ok)
        np.testing.assert_allclose(q, [-0.2], atol=1e-5)

    def test_target_beyond_mimic_limits_fails(self):
        chain = Chain(MIMIC_PRISMATIC, "base", "tip")
        # z = 3 q + 0.5 with q in [-0.5, 0] only reaches [-1.0, 0.5].
        ok, q, _, _ = solve_ik(chain, np.array([0.0, 0.0, 0.8]), np.eye(3), timeout=0.5)
        self.assertFalse(ok)
        self.assertLessEqual(q[0], 0.0 + 1e-9)
        self.assertGreaterEqual(q[0], -0.5 - 1e-9)


class _Logger:
    def __init__(self):
        self.warnings = []

    def info(self, msg):
        pass

    def warning(self, msg):
        self.warnings.append(msg)


class _Node:
    def __init__(self):
        self.logger = _Logger()

    def get_logger(self):
        return self.logger


def _request(
    position,
    quaternion,
    frame="",
    link="",
    seed_names=(),
    seed_positions=(),
    avoid_collisions=False,
    joint_constraints=(),
):
    ns = types.SimpleNamespace
    pose = ns(
        position=ns(x=position[0], y=position[1], z=position[2]),
        orientation=ns(
            x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3]
        ),
    )
    ik_request = ns(
        ik_link_name=link,
        pose_stamped=ns(header=ns(frame_id=frame), pose=pose),
        timeout=ns(sec=1, nanosec=0),
        robot_state=ns(
            joint_state=ns(name=list(seed_names), position=list(seed_positions))
        ),
        avoid_collisions=avoid_collisions,
        constraints=ns(
            joint_constraints=list(joint_constraints),
            position_constraints=[],
            orientation_constraints=[],
            visibility_constraints=[],
        ),
    )
    return ns(ik_request=ik_request)


def _response():
    ns = types.SimpleNamespace
    return ns(
        solution=ns(joint_state=ns(name=[], position=[]), is_diff=False),
        error_code=ns(val=0),
    )


class TestIKServiceValidation(unittest.TestCase):
    def setUp(self):
        self.node = _Node()
        self.chain = Chain(PLANAR_2R, "base", "tip")
        self.service = IKService(self.node, self.chain)
        self.position, rotation = self.chain.fk(np.array([0.3, 0.4]))
        # xyzw quaternion for a yaw of 0.7 rad
        self.quaternion = [0.0, 0.0, np.sin(0.35), np.cos(0.35)]

    def _handle(self, request):
        return self.service.handle(request, _response())

    def test_valid_request_succeeds(self):
        response = self._handle(
            _request(
                self.position,
                self.quaternion,
                seed_names=["j1", "j2"],
                seed_positions=[0.25, 0.45],
            )
        )
        self.assertEqual(response.error_code.val, srv_ik_bridge.SUCCESS)
        solution = dict(
            zip(
                response.solution.joint_state.name,
                response.solution.joint_state.position,
            )
        )
        q = np.array([solution["j1"], solution["j2"]])
        solved_position, solved_rotation = self.chain.fk(q)
        self.assertLess(np.linalg.norm(solved_position - self.position), 1e-4)
        self.assertLess(
            abs(np.arctan2(solved_rotation[1, 0], solved_rotation[0, 0]) - 0.7), 1e-3
        )

    def test_base_frame_with_leading_slash_accepted(self):
        response = self._handle(_request(self.position, self.quaternion, frame="/base"))
        self.assertEqual(response.error_code.val, srv_ik_bridge.SUCCESS)

    def test_unknown_frame_rejected(self):
        response = self._handle(_request(self.position, self.quaternion, frame="other"))
        self.assertEqual(response.error_code.val, srv_ik_bridge.FRAME_TRANSFORM_FAILURE)

    def test_non_finite_position_rejected(self):
        response = self._handle(_request([np.nan, 0.0, 0.0], self.quaternion))
        self.assertEqual(response.error_code.val, srv_ik_bridge.GOAL_STATE_INVALID)

    def test_non_finite_orientation_rejected(self):
        response = self._handle(_request(self.position, [np.inf, 0.0, 0.0, 1.0]))
        self.assertEqual(response.error_code.val, srv_ik_bridge.GOAL_STATE_INVALID)

    def test_zero_norm_quaternion_rejected(self):
        response = self._handle(_request(self.position, [0.0, 0.0, 0.0, 0.0]))
        self.assertEqual(response.error_code.val, srv_ik_bridge.GOAL_STATE_INVALID)

    def test_non_finite_seed_rejected(self):
        response = self._handle(
            _request(
                self.position,
                self.quaternion,
                seed_names=["j1", "j2"],
                seed_positions=[np.nan, 0.0],
            )
        )
        self.assertEqual(response.error_code.val, srv_ik_bridge.INVALID_ROBOT_STATE)

    def test_constraints_rejected(self):
        response = self._handle(
            _request(self.position, self.quaternion, joint_constraints=[object()])
        )
        self.assertEqual(
            response.error_code.val, srv_ik_bridge.GOAL_CONSTRAINTS_VIOLATED
        )

    def test_avoid_collisions_accepted_with_warning(self):
        # SrvKinematicsPlugin hardcodes avoid_collisions=true; the bridge must
        # keep solving (the plugin's caller runs the collision check) but warn.
        response = self._handle(
            _request(self.position, self.quaternion, avoid_collisions=True)
        )
        self.assertEqual(response.error_code.val, srv_ik_bridge.SUCCESS)
        self.assertEqual(len(self.node.logger.warnings), 1)
        response = self._handle(
            _request(self.position, self.quaternion, avoid_collisions=True)
        )
        self.assertEqual(response.error_code.val, srv_ik_bridge.SUCCESS)
        self.assertEqual(len(self.node.logger.warnings), 1)


class TestFkReference(unittest.TestCase):
    def test_planar_arm_matches_analytic_pose(self):
        chain = Chain(PLANAR_2R, "base", "tip")
        q1, q2 = 0.3, -0.8
        position, rotation = chain.fk(np.array([q1, q2]))
        expected = [np.cos(q1) + np.cos(q1 + q2), np.sin(q1) + np.sin(q1 + q2), 0.0]
        np.testing.assert_allclose(position, expected, atol=1e-12)
        yaw = q1 + q2
        expected_rotation = np.array(
            [
                [np.cos(yaw), -np.sin(yaw), 0.0],
                [np.sin(yaw), np.cos(yaw), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        np.testing.assert_allclose(rotation, expected_rotation, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
