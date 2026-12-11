"""The touchscreen's Home and gripper buttons (arm_control events): which go_home action a tap
becomes, and when it becomes none. No ROS2 graph or UE connection required."""

import json
from types import SimpleNamespace

import pytest

from rammp_ui_bridge.arm_buttons import ArmButtonRefused, go_home_action
from rammp_ui_bridge.ros.ui_bridge_node import UiBridgeNode

NOW = 100.0


def grip(position, present=True, when=NOW - 0.1):
    return position, present, when


def test_home():
    assert go_home_action("home_arm", None, NOW) == "home"


@pytest.mark.parametrize("position", [0.0, 0.10])
def test_an_open_gripper_is_closed(position):
    assert go_home_action("toggle_gripper", grip(position), NOW) == "close_gripper"


@pytest.mark.parametrize("position", [0.11, 0.6, 1.0])
def test_a_gripper_not_open_is_opened(position):
    assert go_home_action("toggle_gripper", grip(position), NOW) == "open_gripper"


@pytest.mark.parametrize("state", [None, grip(0.0, present=False), grip(0.0, when=NOW - 1.5)])
def test_the_gripper_is_not_toggled_blind(state):
    with pytest.raises(ArmButtonRefused, match="gripper"):
        go_home_action("toggle_gripper", state, NOW)


@pytest.mark.parametrize("action", ["", None, "dance", ["home_arm"]])
def test_an_unknown_action_is_refused(action):
    with pytest.raises(ArmButtonRefused, match="unknown"):
        go_home_action(action, grip(0.0), NOW)


class Log:
    def __init__(self):
        self.errors = []

    def info(self, _):
        pass

    warning = info

    def error(self, text):
        self.errors.append(text)


def tap(action="home_arm", mode="notify", ready=True, gripper=None):
    """One arm_control event through the bridge: (goals sent, errors logged)."""
    log, sent = Log(), []

    class Future:
        def add_done_callback(self, _):
            pass

    def send(goal):
        sent.append((goal.engine_id, goal.action_id, goal.params_json))
        return Future()

    def not_a_panel_tap(*_):
        raise AssertionError("an arm button was offered to the panel's goal")

    node = SimpleNamespace(
        get_logger=lambda: log,
        ue=SimpleNamespace(ui_events_mode=mode),
        _gripper=gripper,
        _execute_action_client=SimpleNamespace(
            server_is_ready=lambda: ready, send_goal_async=send
        ),
        _try_resolve_active_input_goal=not_a_panel_tap,
    )
    for name in ("_on_arm_button", "_on_arm_button_sent"):
        setattr(node, name, getattr(UiBridgeNode, name).__get__(node))
    event = {"event_type": "arm_control", "action": action, "seq": 41}
    UiBridgeNode._on_ue_user_input(node, json.dumps(event))
    return sent, log.errors


def test_a_tap_asks_the_orchestrator_for_go_home():
    assert tap() == ([("go_home", "home", "{}")], [])


def test_a_refused_tap_sends_nothing_and_says_why():
    sent, errors = tap("toggle_gripper")
    assert sent == []
    assert "gripper" in errors[0]


def test_a_tap_with_no_orchestrator_is_dropped_not_kept():
    sent, errors = tap(ready=False)
    assert sent == []
    assert "orchestrator" in errors[0]


def test_a_tap_in_poll_mode_is_dropped():
    # Its first poll replays the taps UE still holds from before the bridge started.
    sent, errors = tap(mode="poll")
    assert sent == []
    assert "poll" in errors[0]
