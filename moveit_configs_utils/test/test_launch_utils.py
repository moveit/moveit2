import os

import pytest
from ament_index_python.packages import get_package_prefix

from moveit_configs_utils import launch_utils
from moveit_configs_utils.launch_utils import multi_threaded_component_container


def fake_rclcpp_components(monkeypatch, tmp_path, version):
    """Make rclcpp_components look like the given version is installed."""
    (tmp_path / "package.xml").write_text(
        f'<?xml version="1.0"?>\n<package format="3">\n'
        f"  <name>rclcpp_components</name>\n  <version>{version}</version>\n</package>\n"
    )
    monkeypatch.setattr(
        launch_utils, "get_package_share_directory", lambda package: str(tmp_path)
    )


MT_EXECUTOR = {
    "package": "rclcpp_components",
    "executable": "component_container",
    "arguments": ["--executor-type", "multi-threaded"],
}
LEGACY_MT_CONTAINER = {
    "package": "rclcpp_components",
    "executable": "component_container_mt",
}


@pytest.mark.parametrize(
    "version, expected",
    [
        # Humble and Jazzy have no --executor-type option.
        ("16.0.17", LEGACY_MT_CONTAINER),
        ("28.1.15", LEGACY_MT_CONTAINER),
        ("31.0.3", LEGACY_MT_CONTAINER),
        # --executor-type first shipped in 32.0.0 (Lyrical).
        ("32.0.0", MT_EXECUTOR),
        ("32.0.8", MT_EXECUTOR),
        # Rolling removed component_container_mt.
        ("33.3.0", MT_EXECUTOR),
    ],
)
def test_multi_threaded_component_container_by_version(
    monkeypatch, tmp_path, version, expected
):
    fake_rclcpp_components(monkeypatch, tmp_path, version)
    assert multi_threaded_component_container() == expected


def test_multi_threaded_component_container_returns_new_list_each_call(
    monkeypatch, tmp_path
):
    fake_rclcpp_components(monkeypatch, tmp_path, "33.3.0")
    multi_threaded_component_container()["arguments"].append("--isolated")
    assert multi_threaded_component_container() == MT_EXECUTOR


def test_multi_threaded_component_container_rejects_unparsable_version(
    monkeypatch, tmp_path
):
    fake_rclcpp_components(monkeypatch, tmp_path, "not-a-version")
    with pytest.raises(ValueError):
        multi_threaded_component_container()


def test_multi_threaded_component_container_executable_is_installed():
    # Checks the installed rclcpp_components, so it catches a container
    # that the current distro no longer ships.
    executable = multi_threaded_component_container()["executable"]
    path = os.path.join(
        get_package_prefix("rclcpp_components"), "lib", "rclcpp_components", executable
    )
    assert os.access(path, os.X_OK), f"{path} is not an installed executable"
