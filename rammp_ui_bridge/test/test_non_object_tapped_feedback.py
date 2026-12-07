"""Unit tests for a tap off everything with no pixel at all: what an engine
is told (non_object_tapped_feedback), and that the active RequestUserInput
goal gets it -- no ROS2 graph or UE connection required.

Companion to test_image_tapped_feedback.py (rammp-org/rammp-UI-bridge#28):
image_tapped is a tap on a camera image away from every object (has a
pixel); non_object_tapped is UE's own "tap off to deselect" gesture --
the 3D view away from every object, or a non-button panel area -- which
has none.
"""

import json
import threading
from types import SimpleNamespace

from rammp_ui_bridge.ros.ui_bridge_node import UiBridgeNode, non_object_tapped_feedback

# What UE sends for a tap off everything in the 3D view (ramms-ui README,
# "tap off to deselect"): an empty instance_id and no pixel.
NON_OBJECT_TAP = {
    "event_type": "object_tapped",
    "instance_id": "",
    "stream_id": "scene",
    "seq": 13,
}


def test_a_tap_off_everything_forwards_as_non_object_tapped():
    assert non_object_tapped_feedback(NON_OBJECT_TAP) == {
        "event_type": "non_object_tapped",
        "stream_id": "scene",
    }


def test_a_non_object_tap_without_a_stream_id_omits_it():
    assert non_object_tapped_feedback({"event_type": "object_tapped", "instance_id": ""}) == {
        "event_type": "non_object_tapped",
    }


def test_an_image_tap_is_not_a_non_object_tap():
    # Has a pixel -- that's image_tapped's case, not this one.
    tap = {**NON_OBJECT_TAP, "tap_point": [232.6, 300.1], "image_size": [640, 360]}
    assert non_object_tapped_feedback(tap) is None


def test_a_tap_on_an_object_is_not_a_non_object_tap():
    assert non_object_tapped_feedback({**NON_OBJECT_TAP, "instance_id": "cup_1"}) is None


def _resolve(command, object_ids=frozenset({"spot_1"})):
    """Runs ``command`` against an active goal offering ``object_ids``.
    Returns (consumed, the feedback_json objects published, the goal's state)."""
    published = []
    goal_handle = SimpleNamespace(publish_feedback=lambda fb: published.append(json.loads(fb.feedback_json)))
    goal_state = {"object_ids": object_ids, "selected_instance_id": "spot_1", "goal_handle": goal_handle}
    node = SimpleNamespace(_active_input_lock=threading.Lock(), _active_input_goal=goal_state)
    consumed = UiBridgeNode._try_resolve_active_input_goal(node, command["event_type"], command)
    return consumed, published, goal_state


def test_the_active_goal_gets_a_non_object_tap_and_keeps_its_selection():
    consumed, published, goal_state = _resolve(NON_OBJECT_TAP)
    assert consumed
    assert published == [non_object_tapped_feedback(NON_OBJECT_TAP)]
    assert goal_state["selected_instance_id"] == "spot_1"


def test_a_goal_offering_no_objects_gets_a_non_object_tap():
    consumed, published, _ = _resolve(NON_OBJECT_TAP, object_ids=frozenset())
    assert consumed
    assert published == [{"event_type": "non_object_tapped", "stream_id": "scene"}]
