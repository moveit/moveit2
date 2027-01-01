import pytest

from moveit_configs_utils import MoveItConfigsBuilder


@pytest.fixture
def config_package(tmp_path, monkeypatch):
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "test_robot_moveit_config").touch()
    config = tmp_path / "share/test_robot_moveit_config/config"
    config.mkdir(parents=True)
    (config / "test_robot.urdf").write_text(
        '<robot name="test_robot"><link name="base"/></robot>'
    )
    (config / "test_robot.srdf").write_text('<robot name="test_robot"/>')
    (config / "kinematics.yaml").write_text("{}")
    (config / "joint_limits.yaml").write_text("joint_limits: {}")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    return config


@pytest.mark.parametrize("invalid_name", ["bogus_planning-yaml", "_planning.yaml"])
def test_planner_discovery_requires_valid_yaml_suffix(config_package, invalid_name):
    (config_package / "valid_planning.yaml").write_text("planning_plugins: []")
    (config_package / invalid_name).write_text("{}")

    builder = MoveItConfigsBuilder("test_robot").planning_pipelines(load_all=False)
    pipelines = builder.to_moveit_configs().planning_pipelines
    assert pipelines["planning_pipelines"] == ["valid"]
    assert pipelines["default_planning_pipeline"] == "valid"


@pytest.mark.parametrize(
    "invalid_name", ["bogus_controllers-yaml", "_controllers.yaml"]
)
def test_controller_discovery_requires_valid_yaml_suffix(config_package, invalid_name):
    (config_package / "valid_controllers.yaml").write_text("controller_marker: valid")
    (config_package / invalid_name).write_text("{}")

    builder = MoveItConfigsBuilder("test_robot").planning_pipelines(pipelines=["ompl"])
    builder.trajectory_execution()
    assert (
        builder.to_moveit_configs().trajectory_execution["controller_marker"] == "valid"
    )
