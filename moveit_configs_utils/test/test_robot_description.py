from launch import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
import pytest

from moveit_configs_utils import MoveItConfigsBuilder


@pytest.fixture
def builder(tmp_path, monkeypatch):
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "test_robot_moveit_config").touch()
    config = tmp_path / "share/test_robot_moveit_config/config"
    config.mkdir(parents=True)
    (config / "test_robot.urdf.xacro").write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test_robot">'
        '<xacro:arg name="link_name" default="base"/>'
        '<link name="$(arg link_name)"/></robot>'
    )
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    return MoveItConfigsBuilder("test_robot", robot_description="custom_description")


def test_get_robot_description_without_srdf(builder):
    description = builder.get_robot_description()
    assert '<link name="base"' in description["custom_description"]

    builder.robot_description(mappings={"link_name": "tool"})
    description = builder.get_robot_description()
    assert '<link name="tool"' in description["custom_description"]
    description.clear()
    assert "custom_description" in builder.get_robot_description()


def test_get_deferred_robot_description(builder):
    builder.robot_description(mappings={"link_name": LaunchConfiguration("link")})
    description = builder.get_robot_description()["custom_description"]
    assert isinstance(description, ParameterValue)
    context = LaunchContext()
    context.launch_configurations["link"] = "tool"
    assert '<link name="tool"' in description.evaluate(context)
