import pytest
import yaml
from xml.etree import ElementTree

from moveit_configs_utils import MoveItConfigsBuilder


@pytest.mark.parametrize(
    "saved_args, expected",
    [
        ('robot_name:=custom label:="two words"', "two words"),
        ('robot_name:=custom label:="two := words"', "two := words"),
        ("robot_name:=custom\tlabel:=plain", "plain"),
    ],
)
def test_saved_xacro_arguments(tmp_path, monkeypatch, saved_args, expected):
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "test_robot_moveit_config").touch()
    package = tmp_path / "share/test_robot_moveit_config"
    config = package / "config"
    config.mkdir(parents=True)
    (config / "test_robot.urdf.xacro").write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="$(arg robot_name)">'
        '<xacro:arg name="robot_name" default="default"/>'
        '<xacro:arg name="label" default="default"/>'
        '<link name="base"><visual name="$(arg label)"/></link></robot>'
    )
    (config / "test_robot.srdf").write_text('<robot name="custom"/>')
    (config / "kinematics.yaml").write_text("{}")
    (config / "joint_limits.yaml").write_text("joint_limits: {}")
    (package / ".setup_assistant").write_text(
        yaml.safe_dump(
            {"moveit_setup_assistant_config": {"urdf": {"xacro_args": saved_args}}}
        )
    )
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))

    builder = MoveItConfigsBuilder("test_robot").planning_pipelines(pipelines=["ompl"])
    description = builder.to_moveit_configs().robot_description["robot_description"]
    root = ElementTree.fromstring(description)
    assert root.attrib["name"] == "custom"
    assert root.find("link/visual").attrib["name"] == expected
