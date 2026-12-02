from unittest.mock import Mock, patch

import pytest
from launch import LaunchDescription

from moveit_configs_utils.launch_utils import add_debuggable_node


@pytest.mark.parametrize("arguments", [None, [], ["--example"]])
def test_debug_arguments_are_added_without_mutating_normal_arguments(arguments):
    original = None if arguments is None else arguments.copy()
    debug_args = ["--debug"]
    kwargs = {} if arguments is None else {"arguments": arguments}
    description = LaunchDescription()

    # Capture the Node constructor arguments. No running ROS nodes are needed.
    with patch("moveit_configs_utils.launch_utils.Node") as node:
        standard_node, debug_node = Mock(), Mock()
        node.side_effect = [standard_node, debug_node]
        add_debuggable_node(
            description,
            package="example_package",
            executable="example_node",
            extra_debug_args=debug_args,
            **kwargs,
        )

    normal, debug = [call.kwargs for call in node.call_args_list]
    assert arguments == original
    assert debug_args == ["--debug"]
    assert normal.get("arguments") == original
    assert debug["arguments"] == (original or []) + debug_args
    assert description.entities == [standard_node, debug_node]
