"""Tests for how ``UnrealRemoteWebsocket`` carries traffic to and from UE:

- inputs go out as WS ``"object.call"`` messages (no reply from UE);
- preset discovery is one ``/remote/batch`` request;
- tunnelled requests are matched to replies by ``RequestId``;
- UI events arrive as ``UIEventsJson`` change notifications, dispatched once
  each, in order, only after this connection's baseline.

The unit tests bypass ``__init__`` (which starts a real connection thread)
via ``object.__new__``, as test_resolve_functions_cache.py does. The last test
runs the real client against ``mocks/mock_ue.py`` over a loopback WebSocket.
"""

import asyncio
import json
import socket
import threading
import time

from rammp_ui_bridge.unreal_remote_websocket import UnrealRemoteWebsocket

RECEIVER = "/Game/Maps/Map_UI.Map_UI:PersistentLevel.RammsBridgeReceiver_1"


class _FakeWs:
    def __init__(self):
        self.sent = []

    async def send(self, text):
        self.sent.append(json.loads(text))


def _make_client(received=None):
    client = object.__new__(UnrealRemoteWebsocket)
    client.preset = "RCPS"
    client.ui_events_mode = "notify"
    client.default_timeout = 1.0
    client.ws_client = _FakeWs()
    client.user_input_callback = (lambda raw: received.append(json.loads(raw))) if received is not None else None
    client._pending_requests = {}
    client._next_request_id = 1
    client._function_resolution = {}
    client._last_logged_resolution = None
    client._ui_events_resolution = {"preset": "RCPS", "label": "UIEvents Json", "object_paths": [RECEIVER]}
    client._ui_events_cursor = None
    client._ui_events_baseline_generation = -1
    client._early_changed_fields = []
    client._connection_generation = 1
    client._ensure_resolved_attempted_generation = -1
    client._quiet_response_pending = False
    client._last_logged_error_response = None
    client._value_change_queue = asyncio.Queue()
    client.loop = None
    return client


def _value(latest, *events):
    return json.dumps({"latest_seq": latest, "events": [dict(e, seq=s) for s, e in events]})


def _press(button):
    return {"event_type": "button_press", "button_id": button}


def test_dispatches_only_new_events_in_order():
    received = []
    client = _make_client(received)
    client._ui_events_cursor = 4
    # One notification carrying three new events (UE coalesced them) and two old ones.
    client._on_ui_events_value(_value(7, (3, _press("old_3")), (4, _press("old_4")), (6, _press("b")), (5, _press("a")), (7, _press("c"))))
    assert [e["button_id"] for e in received] == ["a", "b", "c"]
    assert client._ui_events_cursor == 7
    # The same value again (or an older one) dispatches nothing.
    client._on_ui_events_value(_value(7, (5, _press("a")), (6, _press("b")), (7, _press("c"))))
    assert len(received) == 3


def test_sequence_restart_takes_everything_as_new():
    received = []
    client = _make_client(received)
    client._ui_events_cursor = 40
    client._on_ui_events_value(_value(2, (1, _press("x")), (2, _press("y"))))
    assert [e["button_id"] for e in received] == ["x", "y"]
    assert client._ui_events_cursor == 2


def test_notifications_before_the_baseline_are_held_then_filtered():
    received = []
    client = _make_client(received)
    field_old = {"PropertyLabel": "UIEvents Json", "PropertyValue": _value(9, (9, _press("stale")))}
    field_new = {"PropertyLabel": "UIEvents Json", "PropertyValue": _value(10, (9, _press("stale")), (10, _press("fresh")))}
    client._on_ws_message({"Type": "PresetFieldsChanged", "PresetName": "RCPS", "ChangedFields": [field_old]}, "")
    client._on_ws_message({"Type": "PresetFieldsChanged", "PresetName": "RCPS", "ChangedFields": [field_new]}, "")
    assert received == []  # no baseline yet

    async def _latest():
        return 9  # UE's latest_seq when the baseline was read

    client._read_ui_events_latest_seq = _latest
    asyncio.run(client._ensure_ui_events_baseline())
    assert [e["button_id"] for e in received] == ["fresh"]
    assert client._ui_events_baseline_generation == 1


def test_other_changed_fields_still_reach_the_legacy_queue():
    client = _make_client([])
    client._ui_events_cursor = 0
    other = {"PropertyLabel": "LastUIEventJSON", "PropertyValue": "{}"}
    events = {"PropertyLabel": "UIEvents Json", "PropertyValue": _value(1, (1, _press("a")))}
    client._on_ws_message({"PresetName": "RCPS", "ChangedFields": [events, other]}, "")
    assert client._value_change_queue.qsize() == 1
    assert client._value_change_queue.get_nowait() == other


def test_resolved_calls_go_out_as_object_call():
    client = _make_client()
    client._function_resolution = {
        "UpdateDetectedObjects": {
            "preset": "RCPS",
            "display_name": "Update Detected Objects",
            "function": "UpdateDetectedObjects",
            "object_paths": [RECEIVER],
        }
    }
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    client.loop = loop
    client.call_resolved_function("UpdateDetectedObjects", {"DetectedObjectsJSON": "{}"})
    for _ in range(50):
        if client.ws_client.sent:
            break
        time.sleep(0.01)
    loop.call_soon_threadsafe(loop.stop)
    assert client.ws_client.sent == [
        {
            "MessageName": "object.call",
            "Parameters": {
                "ObjectPath": RECEIVER,
                "FunctionName": "UpdateDetectedObjects",
                "Parameters": {"DetectedObjectsJSON": "{}"},
                "GenerateTransaction": False,
            },
        }
    ]


def test_replies_are_matched_by_request_id():
    client = _make_client()

    async def _run():
        first = asyncio.create_task(client.http_request("/remote/a"))
        second = asyncio.create_task(client.http_request("/remote/b"))
        await asyncio.sleep(0)
        ids = {m["Parameters"]["Url"]: m["Parameters"]["RequestId"] for m in client.ws_client.sent}
        # Replies in the opposite order, plus one nobody asked for.
        client._on_ws_message({"RequestId": -1, "ResponseCode": 200, "ResponseBody": "stray"}, "")
        client._on_ws_message({"RequestId": ids["/remote/b"], "ResponseCode": 200, "ResponseBody": "B"}, "")
        client._on_ws_message({"RequestId": ids["/remote/a"], "ResponseCode": 200, "ResponseBody": "A"}, "")
        return await first, await second

    a, b = asyncio.run(_run())
    assert a["ResponseBody"] == "A" and b["ResponseBody"] == "B"
    assert client._pending_requests == {}


def test_discovery_is_one_batch_and_records_owner_paths():
    client = _make_client()
    sent_batches = []

    async def _get_presets(timeout=None):
        return [{"Name": "RCPS"}, {"Name": "RCP_RammsBridge"}]

    async def _batch(requests, timeout=None):
        sent_batches.append(requests)
        rcps = {
            "Preset": {
                "Groups": [
                    {
                        "ExposedFunctions": [
                            {
                                "DisplayName": "Update Panel",
                                "UnderlyingFunction": {"Name": "UpdatePanel"},
                                "OwnerObjects": [{"Path": RECEIVER}],
                            }
                        ],
                        "ExposedProperties": [
                            {
                                "DisplayName": "UIEvents Json",
                                "UnderlyingProperty": {"Name": "UIEventsJson"},
                                "OwnerObjects": [{"Path": RECEIVER}],
                            }
                        ],
                    }
                ]
            }
        }
        unbound = {"Preset": {"Groups": [{"ExposedFunctions": [{"DisplayName": "UpdatePanel", "UnderlyingFunction": {"Name": "UpdatePanel"}, "OwnerObjects": []}]}]}}
        return [{"ResponseCode": 200, "ResponseBody": rcps}, {"ResponseCode": 200, "ResponseBody": unbound}]

    async def _baseline():
        client._ui_events_baseline_generation = client._connection_generation

    client.get_presets = _get_presets
    client.batch_requests = _batch
    client._ensure_ui_events_baseline = _baseline
    client._ui_events_resolution = None
    result = asyncio.run(client.resolve_functions())
    assert len(sent_batches) == 1 and [r[0] for r in sent_batches[0]] == ["/remote/preset/RCPS", "/remote/preset/RCP_RammsBridge"]
    assert result["UpdatePanel"]["object_paths"] == [RECEIVER]
    assert result["UpdatePanel"]["function"] == "UpdatePanel"
    assert client._ui_events_resolution == {"preset": "RCPS", "label": "UIEvents Json", "object_paths": [RECEIVER]}


def _free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_end_to_end_against_mock_ue():
    from rammp_ui_bridge.mocks.mock_ue import MockUEServer, _State

    port = _free_port()
    state = _State()
    mock = MockUEServer(state)
    mock_loop = asyncio.new_event_loop()
    threading.Thread(target=lambda: mock_loop.run_until_complete(mock.serve_forever("127.0.0.1", port)), daemon=True).start()
    # Taps from before the bridge connected: must not be replayed.
    for _ in range(50):
        if mock.loop is not None:
            break
        time.sleep(0.02)
    mock.send_user_input({"event_type": "button_press", "button_id": "before_connect"})

    received = []
    client = UnrealRemoteWebsocket(
        host="127.0.0.1", ws_port=port, preset="RCPS", user_input_callback=lambda raw: received.append(json.loads(raw))
    )
    try:
        for _ in range(100):
            if client._ui_events_cursor is not None and "UpdatePanel" in client._function_resolution:
                break
            time.sleep(0.05)
        assert client._ui_events_cursor == 1
        client.call_resolved_function("UpdatePanel", {"PanelJSON": json.dumps({"title": "T", "buttons": []})})
        client.call_resolved_function("SetAllJointTargets", {"Values": [1.0, 2.0]})
        for _ in range(50):
            if state.panel.get("title") == "T" and state.arm_joint_states:
                break
            time.sleep(0.05)
        assert state.panel.get("title") == "T"
        assert state.arm_joint_states == {"values": [1.0, 2.0]}
        mock.send_user_input({"event_type": "button_press", "button_id": "one"})
        mock.send_user_input({"event_type": "button_press", "button_id": "two"})
        for _ in range(50):
            if len(received) >= 2:
                break
            time.sleep(0.05)
        assert [e["button_id"] for e in received] == ["one", "two"]
    finally:
        client.shutdown()
