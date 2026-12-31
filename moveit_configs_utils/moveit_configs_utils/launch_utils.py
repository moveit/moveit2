import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

# First rclcpp_components release whose component_container takes --executor-type
# (ros2/rclcpp#3134, Lyrical). Rolling removed component_container_mt (ros2/rclcpp#3447).
_EXECUTOR_TYPE_OPTION_VERSION = (32, 0, 0)


def multi_threaded_component_container():
    """Return the ComposableNodeContainer arguments for a multi-threaded component container.

    Pass the result as keyword arguments, for example
    ``ComposableNodeContainer(name="container", namespace="/", **multi_threaded_component_container(), ...)``.

    Lyrical and later use ``component_container --executor-type multi-threaded``. Humble and Jazzy
    use ``component_container_mt``, because their ``component_container`` has no ``--executor-type``.
    Remove the component_container_mt branch when Jazzy goes EOL.
    """
    package_xml = os.path.join(
        get_package_share_directory("rclcpp_components"), "package.xml"
    )
    version = ET.parse(package_xml).getroot().findtext("version", default="")
    try:
        version_tuple = tuple(int(part) for part in version.split(".")[:3])
    except ValueError:
        raise ValueError(
            f"Cannot parse rclcpp_components version '{version}' from {package_xml}"
        ) from None
    if version_tuple >= _EXECUTOR_TYPE_OPTION_VERSION:
        return {
            "package": "rclcpp_components",
            "executable": "component_container",
            "arguments": ["--executor-type", "multi-threaded"],
        }
    return {"package": "rclcpp_components", "executable": "component_container_mt"}


class DeclareBooleanLaunchArg(DeclareLaunchArgument):
    """This launch action declares a launch argument with true and false as the only valid values"""

    def __init__(self, name, *, default_value=False, description=None, **kwargs):
        super().__init__(
            name,
            default_value=str(default_value),
            description=description,
            choices=["true", "false", "True", "False"],
            **kwargs,
        )


def add_debuggable_node(
    ld,
    package,
    executable,
    condition_name="debug",
    commands_file=None,
    extra_debug_args=None,
    **kwargs,
):
    """Adds two versions of a Node to the launch description, one with gdb debugging, controlled by a launch config"""
    standard_node = Node(
        package=package,
        executable=executable,
        condition=UnlessCondition(LaunchConfiguration(condition_name)),
        **kwargs,
    )
    ld.add_action(standard_node)

    if commands_file:
        dash_x_arg = f"-x {commands_file} "
    else:
        dash_x_arg = ""
    prefix = [f"gdb {dash_x_arg}--ex run --args"]

    if "arguments" in kwargs:
        arguments = kwargs["arguments"]
        if extra_debug_args:
            arguments += extra_debug_args
        del kwargs["arguments"]
    else:
        arguments = None

    debug_node = Node(
        package=package,
        executable=executable,
        condition=IfCondition(LaunchConfiguration(condition_name)),
        prefix=prefix,
        arguments=arguments,
        **kwargs,
    )
    ld.add_action(debug_node)
