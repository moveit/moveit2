import pytest
import yaml
from xml.etree import ElementTree

from moveit_configs_utils import MoveItConfigsBuilder


@pytest.mark.parametrize(
    "mappings, expected",
    [(None, "saved"), ({}, "default"), ({"link_name": "explicit"}, "explicit")],
)
def test_explicit_xacro_mappings_override_saved_arguments(
    tmp_path, monkeypatch, mappings, expected
):
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "test_robot_moveit_config").touch()
    package = tmp_path / "share/test_robot_moveit_config"
    config = package / "config"
    config.mkdir(parents=True)
    (config / "test_robot.urdf.xacro").write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test_robot">'
        '<xacro:arg name="link_name" default="default"/>'
        '<link name="$(arg link_name)"/></robot>'
    )
    (config / "test_robot.srdf").write_text('<robot name="test_robot"/>')
    (config / "kinematics.yaml").write_text("{}")
    (config / "joint_limits.yaml").write_text("joint_limits: {}")
    (package / ".setup_assistant").write_text(
        yaml.safe_dump(
            {
                "moveit_setup_assistant_config": {
                    "urdf": {"xacro_args": "link_name:=saved"}
                }
            }
        )
    )
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))

    builder = MoveItConfigsBuilder("test_robot").planning_pipelines(pipelines=["ompl"])
    builder.robot_description(mappings=mappings)
    description = builder.to_moveit_configs().robot_description["robot_description"]
    assert ElementTree.fromstring(description).find("link").attrib["name"] == expected
