"""Unit test for ``UnrealRemoteWebsocket.poll_ui_events_loop()``'s
connection-baseline resync behavior.

Regression test for a replay-of-stale-input bug: UE buffers its last
~16 ``PollUIEvents`` events in a ring buffer that is *not* cleared across
a bridge reconnect/restart. Before this fix, the loop always started a new
connection's first poll at ``SinceSequence=0``, so UE would hand back
whatever stale taps/button-presses it still had buffered from *before*
this connection even existed -- and nothing downstream checks event
age/``seq``, so a stale tap could get matched against whatever
``RequestUserInput`` goal happens to be active right now. The fix treats
each new connection generation's first poll as a baseline-only resync
(adopt UE's current ``LatestSequence``, discard its ``Events``) instead of
dispatching that backlog.

Bypasses ``__init__`` (which spawns real background threads/an asyncio
event loop to connect to UE over a websocket) via ``object.__new__`` --
only the attributes ``poll_ui_events_loop()`` itself touches are set up.
"""

import asyncio

from rammp_ui_bridge.unreal_remote_websocket import UnrealRemoteWebsocket


def _make_client(connection_generation: int = 1) -> UnrealRemoteWebsocket:
    client = object.__new__(UnrealRemoteWebsocket)
    client.ws_shutdown = False
    client.ws_client = object()  # just needs to be non-None
    client.preset = "RCPS"
    client.ui_event_poll_rate_hz = 1000.0  # negligible sleep between polls
    client.ui_event_poll_function = "PollUIEvents"
    client._connection_generation = connection_generation
    client._poll_baseline_generation = -1
    client._ui_event_since_sequence = 0
    client._last_poll_error_response = None
    return client


def _run_with_responses(client: UnrealRemoteWebsocket, responses: list[dict]) -> list[str]:
    received: list[str] = []
    client.user_input_callback = received.append
    call_count = 0

    async def _fake_call(function_name, params, quiet=True, fallback_display_name=None):
        nonlocal call_count
        resp = responses[call_count]
        call_count += 1
        if call_count >= len(responses):
            client.ws_shutdown = True
        return resp

    client.call_resolved_function_and_wait = _fake_call
    asyncio.run(client.poll_ui_events_loop())
    return received


def test_first_poll_of_a_connection_discards_backlog_without_dispatch():
    client = _make_client()
    received = _run_with_responses(
        client,
        [
            # UE's ring buffer still has events from before this
            # connection -- must be discarded, not dispatched.
            {
                "ResponseCode": 200,
                "ResponseBody": {"ReturnedValues": [{"LatestSequence": 50, "Events": ["ev_old_1", "ev_old_2"]}]},
            },
            # A genuinely new event after the resync must still be
            # dispatched normally.
            {
                "ResponseCode": 200,
                "ResponseBody": {"ReturnedValues": [{"LatestSequence": 51, "Events": ["ev_new"]}]},
            },
        ],
    )

    assert received == ["ev_new"]
    assert client._ui_event_since_sequence == 51
    assert client._poll_baseline_generation == 1


def test_reconnect_to_a_new_generation_resyncs_again_without_replay():
    # Simulates a bridge that already polled once (baseline_generation == 1,
    # since_sequence == 51 from a prior connection) and then reconnected
    # (generation bumped to 2) -- the next poll must resync again instead
    # of replaying UE's backlog relative to the stale since_sequence.
    client = _make_client(connection_generation=2)
    client._poll_baseline_generation = 1
    client._ui_event_since_sequence = 51

    received = _run_with_responses(
        client,
        [
            {
                "ResponseCode": 200,
                "ResponseBody": {"ReturnedValues": [{"LatestSequence": 60, "Events": ["ev_stale"]}]},
            },
            {
                "ResponseCode": 200,
                "ResponseBody": {"ReturnedValues": [{"LatestSequence": 61, "Events": ["ev_fresh"]}]},
            },
        ],
    )

    assert received == ["ev_fresh"]
    assert client._ui_event_since_sequence == 61
    assert client._poll_baseline_generation == 2


def test_no_new_events_dispatches_nothing_after_baseline_established():
    client = _make_client()
    client._poll_baseline_generation = 1  # already resynced in a prior poll
    client._ui_event_since_sequence = 50

    received = _run_with_responses(
        client,
        [
            {"ResponseCode": 200, "ResponseBody": {"ReturnedValues": [{"LatestSequence": 50, "Events": []}]}},
        ],
    )

    assert received == []
    assert client._ui_event_since_sequence == 50
