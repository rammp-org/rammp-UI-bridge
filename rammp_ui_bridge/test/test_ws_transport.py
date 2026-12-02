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
import sys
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
    client._fallback_pending = {}
    client._fallback_in_flight = set()
    client._fallback_warned = set()
    client._latest_call = {}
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


def _wait(predicate, timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def test_unresolved_fallback_sends_only_the_newest_call_while_one_is_unanswered():
    client = _make_client()
    client._ensure_resolved_attempted_generation = client._connection_generation  # no on-demand resolve
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    client.loop = loop
    sent = client.ws_client.sent
    try:
        for i in range(5):
            client.call_resolved_function(
                "UpdateDetectedObjects", {"DetectedObjectsJSON": str(i)}, fallback_display_name="Update Detected Objects"
            )
        assert _wait(lambda: len(sent) == 1, 1.0)
        time.sleep(0.1)
        assert len(sent) == 1  # the others wait for its reply
        first = sent[0]["Parameters"]
        assert first["Url"] == "/remote/preset/RCPS/function/Update Detected Objects"
        assert first["Body"]["Parameters"] == {"DetectedObjectsJSON": "0"}
        loop.call_soon_threadsafe(client._on_ws_message, {"RequestId": first["RequestId"], "ResponseCode": 200}, "")
        assert _wait(lambda: len(sent) == 2, 1.0)
        second = sent[1]["Parameters"]
        assert second["Body"]["Parameters"] == {"DetectedObjectsJSON": "4"}  # the newest, not 1..3

        # Resolved meanwhile: the next call goes out as object.call, and nothing
        # older follows it when the outstanding fallback is answered.
        client._function_resolution = {
            "UpdateDetectedObjects": {
                "preset": "RCPS",
                "display_name": "Update Detected Objects",
                "function": "UpdateDetectedObjects",
                "object_paths": [RECEIVER],
            }
        }
        client.call_resolved_function("UpdateDetectedObjects", {"DetectedObjectsJSON": "5"})
        assert _wait(lambda: len(sent) == 3, 1.0)
        assert sent[2]["MessageName"] == "object.call"
        assert sent[2]["Parameters"]["Parameters"] == {"DetectedObjectsJSON": "5"}
        loop.call_soon_threadsafe(client._on_ws_message, {"RequestId": second["RequestId"], "ResponseCode": 200}, "")
        time.sleep(0.2)
        assert len(sent) == 3
    finally:
        loop.call_soon_threadsafe(loop.stop)


def test_fallback_inputs_leave_room_for_discovery_against_paced_ue():
    """UE writes one message per frame and replies to every tunnelled call.
    With the receiver bound only after 1.5 s, the node's inputs (40/s objects,
    10/s joints) go out as fallbacks first. Unpaced, their replies queued
    faster than UE sent them, discovery timed out from then on, and no UI
    event ever arrived (measured against RammpUI)."""
    from rammp_ui_bridge.mocks.mock_ue import MockUEServer, _State

    port = _free_port()
    state = _State()
    mock = MockUEServer(state, frame_rate=24.0, receiver_bound_after_s=1.5)
    mock_loop = asyncio.new_event_loop()
    threading.Thread(target=lambda: mock_loop.run_until_complete(mock.serve_forever("127.0.0.1", port)), daemon=True).start()
    assert _wait(lambda: mock.loop is not None, 2.0)
    received = []
    client = UnrealRemoteWebsocket(
        host="127.0.0.1",
        ws_port=port,
        preset="RCPS",
        user_input_callback=lambda raw: received.append(json.loads(raw)),
        function_resolve_period_s=1.0,
    )
    stop = threading.Event()

    def inputs():
        n = 0
        while not stop.is_set():
            n += 1
            client.call_resolved_function(
                "UpdateDetectedObjects",
                {"DetectedObjectsJSON": json.dumps({"objects": [], "n": n})},
                fallback_display_name="Update Detected Objects",
            )
            if n % 4 == 0:
                client.call_resolved_function(
                    "SetAllJointTargets", {"Values": [float(n)]}, fallback_display_name="Set All Joint Targets"
                )
            time.sleep(0.025)

    sender = threading.Thread(target=inputs, daemon=True)
    sender.start()
    try:
        assert _wait(
            lambda: "UpdateDetectedObjects" in client._function_resolution and client._ui_events_cursor is not None, 6.0
        ), f"never resolved; UE's outbound queue reached {mock.max_outbox}"
        mock.send_user_input({"event_type": "button_press", "button_id": "after_bind"})
        assert _wait(lambda: received, 2.0)
        assert [e["button_id"] for e in received] == ["after_bind"]
        assert mock.max_outbox < 24, f"UE's outbound queue reached {mock.max_outbox} (a second of frames)"
    finally:
        stop.set()
        sender.join()
        client.shutdown()


def test_held_snapshots_older_than_the_baseline_are_not_a_sequence_restart():
    """Baseline 10, with snapshots 9, 10 and 11 held from before it: only
    event 11 is new. Taking snapshot 9 for UE restarting its sequence would
    replay the stale taps 9 and 10 into whatever goal is active now."""
    received = []
    client = _make_client(received)
    for latest in (9, 10, 12, 11):  # 12 before 11: held snapshots compare to the cursor, not the baseline
        events = [(s, _press(f"tap{s}")) for s in range(max(1, latest - 2), latest + 1)]
        field = {"PropertyLabel": "UIEvents Json", "PropertyValue": _value(latest, *events)}
        client._on_ws_message({"Type": "PresetFieldsChanged", "PresetName": "RCPS", "ChangedFields": [field]}, "")

    async def _latest():
        return 10

    client._read_ui_events_latest_seq = _latest
    asyncio.run(client._ensure_ui_events_baseline())
    assert [e["button_id"] for e in received] == ["tap11", "tap12"]
    assert client._ui_events_cursor == 12


def test_a_second_baseline_read_does_not_rewind_the_cursor():
    """Two baseline reads in flight at once: the later reply (an older
    latest_seq) must not move the cursor back over an event already
    dispatched, which would deliver it again."""
    received = []
    client = _make_client(received)
    replies = [asyncio.Event(), asyncio.Event()]
    values = [9, 9]
    order = []

    async def _latest():
        index = len(order)
        order.append(index)
        await replies[index].wait()
        return values[index]

    client._read_ui_events_latest_seq = _latest

    async def run():
        a = asyncio.ensure_future(client._ensure_ui_events_baseline())
        b = asyncio.ensure_future(client._ensure_ui_events_baseline())
        await asyncio.sleep(0)
        replies[0].set()
        await a
        client._on_ui_events_value(_value(10, (10, _press("ten"))))
        replies[1].set()
        await b
        client._on_ui_events_value(_value(11, (10, _press("ten")), (11, _press("eleven"))))

    asyncio.run(run())
    assert [e["button_id"] for e in received] == ["ten", "eleven"]


def test_concurrent_resolves_share_one_discovery_pass():
    client = _make_client()
    passes = []

    async def _pass():
        passes.append(1)
        await asyncio.sleep(0.05)
        return {"UpdatePanel": {"preset": "RCPS"}}

    client._resolve_functions_pass = _pass

    async def run():
        return await asyncio.gather(client.resolve_functions(), client.resolve_functions())

    results = asyncio.run(run())
    assert len(passes) == 1
    assert results[0] == results[1] == {"UpdatePanel": {"preset": "RCPS"}}


def test_a_reconnect_forgets_owner_paths_until_rediscovery():
    """A restarted UE can have recreated its objects at other paths, and an
    object.call to a stale one fails with no reply: after a reconnect the
    calls take the fallback until discovery has run again."""
    client = _make_client()
    client._function_resolution = {
        "UpdatePanel": {"preset": "RCPS", "display_name": "Update Panel", "function": "UpdatePanel", "object_paths": [RECEIVER]}
    }
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    client.loop = loop
    try:
        new_ws = _FakeWs()
        client._on_connected(new_ws)
        assert client._function_resolution == {}
        client._ensure_resolved_attempted_generation = client._connection_generation  # no on-demand resolve
        client.call_resolved_function("UpdatePanel", {"PanelJSON": "{}"}, fallback_display_name="Update Panel")
        assert _wait(lambda: new_ws.sent, 1.0)
        assert new_ws.sent[0]["MessageName"] == "http"
        assert new_ws.sent[0]["Parameters"]["Url"] == "/remote/preset/RCPS/function/Update Panel"
    finally:
        loop.call_soon_threadsafe(loop.stop)


def test_mock_posts_events_from_many_threads_in_one_order():
    """mock_ue's HTTP page posts taps from handler threads: every event gets
    its own seq, and the notifications go out in seq order."""
    from rammp_ui_bridge.mocks.mock_ue import MockUEServer, _State

    mock = MockUEServer(_State())
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    mock.loop = loop
    sent = []

    class _Recorder:
        async def send(self, text):
            sent.append(json.loads(text))

    mock._ws = _Recorder()
    switch = sys.getswitchinterval()
    sys.setswitchinterval(1e-6)  # switch threads often, so an unserialized post interleaves
    try:
        threads = [
            threading.Thread(target=lambda t=t: [mock.send_user_input(_press(f"t{t}_{i}")) for i in range(25)])
            for t in range(8)
        ]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        assert _wait(lambda: len(sent) == 200, 2.0)
        latest = [json.loads(m["ChangedFields"][0]["PropertyValue"])["latest_seq"] for m in sent]
        assert latest == list(range(1, 201))
    finally:
        sys.setswitchinterval(switch)
        loop.call_soon_threadsafe(loop.stop)


def _panel_sends(sent):
    out = []
    for m in sent:
        p = m["Parameters"]
        if m["MessageName"] == "object.call":
            out.append(("object.call", p["Parameters"].get("PanelJSON")))
        elif m["MessageName"] == "http" and "/function/" in p["Url"]:
            out.append(("http", p["Body"]["Parameters"].get("PanelJSON")))
    return out


def test_a_call_that_waited_for_discovery_does_not_land_after_a_newer_one():
    """The first call on a connection waits for on-demand discovery while a
    newer one goes out as a fallback. Sent when discovery finished, the older
    call reached UE last, as an object.call, and UE kept the older panel."""
    client = _make_client()
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    client.loop = loop
    resolution = {
        "UpdatePanel": {"preset": "RCPS", "display_name": "Update Panel", "function": "UpdatePanel", "object_paths": [RECEIVER]}
    }

    async def _slow_pass():
        await asyncio.sleep(0.3)
        client._function_resolution = dict(resolution)
        return client._function_resolution

    client._resolve_functions_pass = _slow_pass
    sent = client.ws_client.sent
    try:
        client.call_resolved_function("UpdatePanel", {"PanelJSON": "A"}, fallback_display_name="Update Panel")
        time.sleep(0.1)
        client.call_resolved_function("UpdatePanel", {"PanelJSON": "B"}, fallback_display_name="Update Panel")
        assert _wait(lambda: _panel_sends(sent) == [("http", "B")], 1.0)
        fallback = sent[-1]["Parameters"]["RequestId"]
        loop.call_soon_threadsafe(client._on_ws_message, {"RequestId": fallback, "ResponseCode": 200}, "")
        time.sleep(0.5)  # discovery is done: A resumed, and must not be sent
        assert _panel_sends(sent) == [("http", "B")]
        client.call_resolved_function("UpdatePanel", {"PanelJSON": "C"}, fallback_display_name="Update Panel")
        assert _wait(lambda: _panel_sends(sent) == [("http", "B"), ("object.call", "C")], 1.0)
    finally:
        loop.call_soon_threadsafe(loop.stop)


def test_superseded_calls_are_per_function():
    """A newer call for ANOTHER function does not drop a waiting one."""
    client = _make_client()
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    client.loop = loop
    resolution = {
        name: {"preset": "RCPS", "display_name": label, "function": name, "object_paths": [RECEIVER]}
        for name, label in (("UpdatePanel", "Update Panel"), ("OpenCameraFeed", "Open Camera Feed"))
    }

    async def _slow_pass():
        await asyncio.sleep(0.2)
        client._function_resolution = dict(resolution)
        return client._function_resolution

    client._resolve_functions_pass = _slow_pass
    sent = client.ws_client.sent
    try:
        client.call_resolved_function("UpdatePanel", {"PanelJSON": "A"}, fallback_display_name="Update Panel")
        client.call_resolved_function("OpenCameraFeed", {}, fallback_display_name="Open Camera Feed")
        assert _wait(lambda: any(m["MessageName"] == "object.call" and m["Parameters"]["FunctionName"] == "UpdatePanel"
                                 for m in sent), 1.5)
    finally:
        loop.call_soon_threadsafe(loop.stop)
