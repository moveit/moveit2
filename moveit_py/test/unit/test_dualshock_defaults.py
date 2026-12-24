import importlib
import inspect
from pathlib import Path
import sys
from types import ModuleType
from unittest.mock import patch

import pytest


@pytest.fixture
def dualshock_module(monkeypatch):
    # Test the Python client from the source tree without loading native bindings.
    package = ModuleType("moveit")
    package.__path__ = [str(Path(__file__).resolve().parents[2] / "moveit")]
    monkeypatch.setitem(sys.modules, "moveit", package)
    return importlib.import_module("moveit.servo_client.devices.ps4_dualshock")


def test_dualshock_mappings_are_independent(dualshock_module):
    first = dualshock_module.PS4DualShock()
    second = dualshock_module.PS4DualShock()
    first.Axes.LEFT_STICK_X = 9
    first.Buttons.X = 8
    assert second.Axes.LEFT_STICK_X == 0
    assert second.Buttons.X == 0


def test_default_teleop_configs_are_independent(dualshock_module):
    with (
        patch.object(dualshock_module.TeleopDevice, "__init__") as initialize,
        patch.object(dualshock_module.rclpy.logging, "get_logger"),
    ):
        dualshock_module.PS4DualShockTeleop("tool0")
        dualshock_module.PS4DualShockTeleop("tool1")
        explicit = dualshock_module.PS4DualShock()
        dualshock_module.PS4DualShockTeleop("tool2", device_config=explicit)

    first, second, third = [
        call.kwargs["device_config"] for call in initialize.call_args_list
    ]
    assert first is not second
    first.Axes.LEFT_STICK_X = 9
    assert second.Axes.LEFT_STICK_X == 0
    assert third is explicit


def test_teleop_device_remains_abstract(dualshock_module):
    from rclpy.node import Node

    assert issubclass(dualshock_module.TeleopDevice, Node)
    assert inspect.isabstract(dualshock_module.TeleopDevice)
    assert not inspect.isabstract(dualshock_module.PS4DualShockTeleop)
