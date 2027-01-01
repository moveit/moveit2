import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from std_srvs.srv import SetBool


spec = importlib.util.spec_from_file_location(
    "moveit_policy", Path(__file__).resolve().parents[2] / "moveit/policies/policy.py"
)
policy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(policy)


@pytest.mark.parametrize("requested", [True, False])
def test_activation_service_acknowledges_state_change(requested):
    state = SimpleNamespace(_is_active=not requested)
    request = SetBool.Request(data=requested)
    response = SetBool.Response()

    result = policy.Policy.activate_policy(state, request, response)

    assert result is response
    assert state._is_active is requested
    assert result.success
