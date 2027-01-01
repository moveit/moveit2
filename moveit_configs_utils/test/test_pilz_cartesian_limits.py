import pytest

from moveit_configs_utils import MoveItConfigs


@pytest.mark.parametrize("namespace", ["robot_description_planning", "custom_planning"])
def test_cartesian_limits_merge_with_joint_limits(namespace):
    joint_limits = {"joint_limits": {"joint1": {"max_velocity": 1.0}}}
    cartesian_limits = {"cartesian_limits": {"max_trans_vel": 0.5}}
    config = MoveItConfigs(
        joint_limits={namespace: joint_limits},
        pilz_cartesian_limits={namespace: cartesian_limits},
    )

    assert config.to_dict() == {namespace: {**joint_limits, **cartesian_limits}}
    assert config.joint_limits == {
        namespace: {"joint_limits": {"joint1": {"max_velocity": 1.0}}}
    }


def test_cartesian_limits_without_joint_limits():
    config = MoveItConfigs(
        pilz_cartesian_limits={
            "robot_description_planning": {"cartesian_limits": {"max_trans_vel": 0.5}}
        }
    )

    assert config.to_dict() == config.pilz_cartesian_limits
