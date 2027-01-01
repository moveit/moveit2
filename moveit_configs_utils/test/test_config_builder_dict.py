from moveit_configs_utils import MoveItConfigsBuilder


def test_to_dict_does_not_store_generated_parameters(tmp_path, monkeypatch):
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

    builder = MoveItConfigsBuilder("test_robot").planning_pipelines(pipelines=["ompl"])
    builder.parameter("custom", 42)
    assert builder.to_dict(include_moveit_configs=False) == {"custom": 42}

    full = builder.to_dict()
    assert full["custom"] == 42
    assert '<link name="base"' in full["robot_description"]
    assert builder.to_dict(include_moveit_configs=False) == {"custom": 42}

    full["custom"] = 99
    assert builder.to_dict()["custom"] == 42
