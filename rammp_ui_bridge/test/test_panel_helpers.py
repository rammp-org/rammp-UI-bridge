"""Unit tests for the pure JSON-shaping/panel-building helpers in
ui_bridge_node -- no ROS2 or UE connection required.
"""

import json

from rammp_ui_bridge.ros.ui_bridge_node import match_offered_object_id, panel_button_ids


def test_panel_button_ids_extracts_from_engine_supplied_panel():
    panel_json = json.dumps(
        {
            "title": "Confirm",
            "message": "Pick the item?",
            "buttons": [
                {"button_id": "yes", "label": "Yes", "style": "normal"},
                {"button_id": "no", "label": "No", "style": "normal"},
            ],
        }
    )
    assert panel_button_ids(panel_json) == frozenset({"yes", "no"})


def test_panel_button_ids_handles_empty_and_malformed_input():
    assert panel_button_ids("") == frozenset()
    assert panel_button_ids("not json") == frozenset()


def test_match_offered_object_id_ignores_case_and_returns_offered_id():
    offered = frozenset({"table_1610", "microwave_1"})
    assert match_offered_object_id("microwave_1", offered) == "microwave_1"
    assert match_offered_object_id("Table_1610", offered) == "table_1610"
    assert match_offered_object_id("fridge_89", offered) is None
    assert match_offered_object_id("", offered) is None
