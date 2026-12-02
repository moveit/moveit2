import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    "moveit_utils", Path(__file__).resolve().parents[2] / "moveit/utils.py"
)
utils = importlib.util.module_from_spec(spec)
spec.loader.exec_module(utils)


@pytest.mark.parametrize(
    "args",
    [
        ["--params-file"],
        ["--params-file", "--params-file", "second.yaml"],
        ["--params-file", "--ros-args"],
        ["--params-file", "-p", "param:=value"],
        ["--params-file", "--"],
        ["--params-file", ""],
    ],
)
def test_missing_params_file_path(args):
    with pytest.raises(ValueError, match="--params-file requires a path"):
        utils.get_launch_params_filepaths(args)


def test_multiple_params_file_paths():
    assert utils.get_launch_params_filepaths(
        [
            "--ros-args",
            "--params-file",
            "first.yaml",
            "--params-file",
            "second file.yaml",
        ]
    ) == ["first.yaml", "second file.yaml"]


def test_no_params_file_paths():
    assert utils.get_launch_params_filepaths(["--ros-args", "--"]) == []
