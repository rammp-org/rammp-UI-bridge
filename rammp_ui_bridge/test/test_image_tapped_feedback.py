"""Unit tests for a tap on a camera image away from every object: what an
engine is told (image_tapped_feedback), and that the active RequestUserInput
goal gets it -- no ROS2 graph or UE connection required.
"""

import json
import threading
from types import SimpleNamespace

from rammp_ui_bridge.ros.ui_bridge_node import UiBridgeNode, image_tapped_feedback

# What UE sends for a tap on the overlay's image, off its markers (ramms-ui README, "Taps on the image").
IMAGE_TAP = {
    "event_type": "object_tapped",
    "instance_id": "",
    "stream_id": "engine/overlay",
    "tap_point": [232.6, 300.1],
    "image_size": [640, 360],
    "seq": 12,
}


def test_an_image_tap_off_every_object_forwards_the_pixel():
    assert image_tapped_feedback(IMAGE_TAP) == {
        "event_type": "image_tapped",
        "stream_id": "engine/overlay",
        "tap_point": [232.6, 300.1],
        "image_size": [640, 360],
    }


def test_a_deselect_is_not_an_image_tap():
    # A tap off everything in the 3D view: an empty instance_id and no pixel.
    assert image_tapped_feedback({"event_type": "object_tapped", "instance_id": ""}) is None
    assert image_tapped_feedback({"event_type": "object_tapped", "instance_id": "", "stream_id": "scene"}) is None


def test_a_tap_on_an_object_is_not_an_image_tap():
    assert image_tapped_feedback({**IMAGE_TAP, "instance_id": "cup_1"}) is None


def test_a_pixel_without_a_usable_frame_size_is_not_an_image_tap():
    assert image_tapped_feedback({**IMAGE_TAP, "image_size": [0, 360]}) is None


def _resolve(command, object_ids=frozenset({"spot_1"})):
    """Runs ``command`` against an active goal offering ``object_ids``.
    Returns (consumed, the feedback_json objects published, the goal's state)."""
    published = []
    goal_handle = SimpleNamespace(publish_feedback=lambda fb: published.append(json.loads(fb.feedback_json)))
    goal_state = {"object_ids": object_ids, "selected_instance_id": "spot_1", "goal_handle": goal_handle}
    node = SimpleNamespace(_active_input_lock=threading.Lock(), _active_input_goal=goal_state)
    consumed = UiBridgeNode._try_resolve_active_input_goal(node, command["event_type"], command)
    return consumed, published, goal_state


def test_the_active_goal_gets_an_image_tap_and_keeps_its_selection():
    consumed, published, goal_state = _resolve(IMAGE_TAP)
    assert consumed
    assert published == [image_tapped_feedback(IMAGE_TAP)]
    assert goal_state["selected_instance_id"] == "spot_1"


def test_a_goal_offering_no_objects_gets_an_image_tap():
    consumed, published, _ = _resolve(IMAGE_TAP, object_ids=frozenset())
    assert consumed
    assert published[0]["tap_point"] == [232.6, 300.1]


def test_a_tap_on_an_offered_object_is_still_object_tapped():
    consumed, published, _ = _resolve({**IMAGE_TAP, "instance_id": "Spot_1"})
    assert consumed
    assert published == [
        {
            "event_type": "object_tapped",
            "instance_id": "spot_1",
            "stream_id": "engine/overlay",
            "tap_point": [232.6, 300.1],
            "image_size": [640, 360],
        }
    ]


def test_a_deselect_and_a_tap_on_an_unoffered_object_are_still_dropped():
    for command in ({"event_type": "object_tapped", "instance_id": ""}, {**IMAGE_TAP, "instance_id": "cup_9"}):
        consumed, published, _ = _resolve(command)
        assert not consumed
        assert published == []
