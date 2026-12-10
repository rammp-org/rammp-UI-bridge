"""Regression tests for the RequestUserInput accept/execute race
(rammp-org/rammp-UI-bridge#20): an update arriving the instant a goal is
accepted -- before _on_request_user_input_execute has even run -- must be
accepted, not refused with "no active RequestUserInput goal" (which used to
make the engine reopen a second goal, rejected as "another engine's goal is
already active", orphaning it -- see the issue). No ROS2 init or real UE
connection is needed: UiBridgeNode's goal/update callbacks are plain methods
called unbound against a minimal stand-in object providing just the
attributes they touch, same style as test_set_joints_array.py's direct calls
against UiBridgeNode._build_set_joints_array."""

import json
import threading
from types import SimpleNamespace

from rclpy.action import GoalResponse

from rammp_ui_bridge.ros.ui_bridge_node import UiBridgeNode, UpdateUserInputPanel, panel_button_ids

_TOKEN = b"\x01" * 16


class _FakeUe:
    def __init__(self):
        self.calls = []

    def call_resolved_function(self, cpp_name, function_parameters, fallback_display_name=None, fallback_preset=None):
        self.calls.append((cpp_name, function_parameters))


class _FakeLogger:
    def info(self, *args, **kwargs):
        pass

    def warning(self, *args, **kwargs):
        pass


def _make_fake_node(token: bytes = _TOKEN, owner_id: str = "orchestrator") -> SimpleNamespace:
    node = SimpleNamespace()
    node._ui_control_lock = threading.Lock()
    node._ui_owner_id = owner_id
    node._ui_token = token
    node._active_input_lock = threading.Lock()
    node._active_input_goal = None
    node._pending_goal_states = {}
    node.ue = _FakeUe()
    node._push_engine_objects = lambda *args, **kwargs: None
    node.get_logger = lambda: _FakeLogger()
    return node


def _goal_request(engine_id="button_press", token: bytes = _TOKEN, panel_json=None, objects=None):
    payload: dict = {}
    if panel_json is not None:
        payload["panel_json"] = json.dumps(panel_json)
    if objects is not None:
        payload["objects"] = objects
    return SimpleNamespace(engine_id=engine_id, token=list(token), request_json=json.dumps(payload))


def test_goal_accept_records_full_state_and_pushes_the_initial_panel_before_returning():
    node = _make_fake_node()
    goal_request = _goal_request(panel_json={"message": "pick one"})

    response = UiBridgeNode._on_request_user_input_goal(node, goal_request)

    assert response == GoalResponse.ACCEPT
    assert node._active_input_goal is not None
    assert node._active_input_goal["engine_id"] == "button_press"
    # goal_handle only exists once _on_request_user_input_execute runs.
    assert node._active_input_goal["goal_handle"] is None
    assert node.ue.calls and node.ue.calls[0][0] == "UpdatePanel"


def test_an_update_sent_right_after_accept_is_accepted_even_though_execute_hasnt_run_yet():
    node = _make_fake_node()
    goal_request = _goal_request(panel_json={"message": "pick one"})
    assert UiBridgeNode._on_request_user_input_goal(node, goal_request) == GoalResponse.ACCEPT

    # _on_request_user_input_execute is deliberately NOT called here -- this
    # simulates the engine's update landing in the accept-to-execute gap.
    update_request = SimpleNamespace(
        token=list(node._ui_token),
        request_json=json.dumps({"panel_json": json.dumps({"message": "updated"})}),
    )
    response = UpdateUserInputPanel.Response()

    result = UiBridgeNode._on_update_user_input_panel(node, update_request, response)

    assert result.accepted is True
    assert result.message == ""


def test_a_second_goal_in_that_same_gap_is_still_rejected():
    node = _make_fake_node()
    first_panel = {"message": "first", "buttons": [{"button_id": "ok"}]}
    first = _goal_request(engine_id="button_press", panel_json=first_panel)
    assert UiBridgeNode._on_request_user_input_goal(node, first) == GoalResponse.ACCEPT

    second_panel = {"message": "second", "buttons": [{"button_id": "cancel"}]}
    second = _goal_request(engine_id="button_press", panel_json=second_panel)
    assert UiBridgeNode._on_request_user_input_goal(node, second) == GoalResponse.REJECT
    # The first goal's recorded state is untouched by the rejected second one.
    assert node._active_input_goal["button_ids"] == panel_button_ids(json.dumps(first_panel))


def test_a_tap_arriving_before_execute_attaches_goal_handle_is_not_consumed_and_does_not_crash():
    node = _make_fake_node()
    goal_request = _goal_request(panel_json={"message": "pick one"}, objects=[{"instance_id": "cup_1"}])
    assert UiBridgeNode._on_request_user_input_goal(node, goal_request) == GoalResponse.ACCEPT

    # goal_handle is still None (execute hasn't run) -- must not crash.
    consumed = UiBridgeNode._try_resolve_active_input_goal(
        node, "object_tapped", {"instance_id": "cup_1", "stream_id": "scene"}
    )
    assert consumed is False
