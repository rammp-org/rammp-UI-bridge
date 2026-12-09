"""Generic client for Unreal Engine's Remote Control WebSocket API.

Robot/demo-agnostic: talks to a UE preset by name, exposes ``call_function``
for pushing data/events into UE, and surfaces UE "UserInput" property
changes via a callback. Originally vendored from
``rammp_prototype_gui.unreal_remote_websocket`` (the Gen1 prototype GUI
bridge) -- this transport layer was never robot-specific, only the message
schemas built on top of it were.

How traffic is carried (and why):

UE services its Remote Control WebSocket server once per frame, and writes
at most ONE queued outbound message per client per frame; its outbound queue
has no limit. On the Jetson (24 FPS) that is 24 messages/s to this bridge, in
total. Every request sent through the WS ``"http"`` tunnel gets a reply
message, so tunnelled calls faster than that pile up in UE and every later
reply (and event) arrives later and later. So:

- Inputs into UE (detected objects, joint targets, panels, camera feed
  show/hide) go out as WS ``"object.call"`` messages, which UE answers with
  nothing. ``resolve_functions`` finds each function's owner object path.
- The few requests that need an answer (preset discovery, the UI-event
  baseline) carry a ``RequestId``, which UE echoes in its reply, and several
  of them go in one ``/remote/batch`` request where they can.
- UI events (taps, button presses) arrive as ``PresetFieldsChanged``
  notifications of the preset's ``UIEventsJson`` property (UE's last 16
  events with their sequence numbers), so nothing polls. See
  ``_on_ui_events_value``.
"""

from __future__ import annotations

import json
import logging
from typing import Any, Optional, Callable
import asyncio
import websockets
import threading
from asyncio import Lock, Queue

logger = logging.getLogger(__name__)
# Debug-level traffic logging (every outbound command + every raw inbound
# message/response from UE) is only useful if something actually emits it --
# this module runs on its own background thread inside ui_bridge_node, which
# never configures Python's stdlib logging itself, so without a handler here
# these .debug() calls would be silently dropped by the logging module's
# WARNING-level "handler of last resort". Attach our own handler here so this
# traffic *can* be seen, but default the level to INFO (quiet) -- every
# call_function()/poll response used to log at DEBUG unconditionally, which
# floods the console at a high-frequency poll/forward rate. ui_bridge_node
# raises this back to DEBUG at startup via its own ue_log_level parameter
# when per-call WS traffic needs to be inspected.
if not logger.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(asctime)s [%(name)s] %(levelname)s: %(message)s"))
    logger.addHandler(_handler)
    logger.propagate = False
    logger.setLevel(logging.INFO)


class UnrealRemoteError(Exception):
    """Raised when a remote control API call fails."""

    pass


UserInputCallback = Callable[[str], None]

# The RammsBridgeReceiver property UE publishes its recent UI events through:
# {"latest_seq": N, "events": [{..., "seq": n}, ...]} (the last 16 events).
# Matched by its C++ name (UnderlyingProperty.Name), which the Remote Control
# UI can't rename, like the functions below.
UI_EVENTS_PROPERTY_CPP_NAME = "UIEventsJson"

# How UI events reach the bridge: "notify" (UE pushes UIEventsJson changes;
# the default) or "poll" (the PollUIEvents loop, kept as a fallback).
UI_EVENTS_MODES = ("notify", "poll")

# How long a fallback call (a tunnelled preset call made while its function is
# not resolved yet) waits for UE's reply before the next one for the same
# function may go out. Long on purpose: the wait is what keeps the fallback
# inside UE's one-message-per-frame budget, and a reply that does come late
# still finds nothing waiting for it (it is dropped as unmatched).
FALLBACK_REPLY_TIMEOUT_S = 5.0

# UFUNCTION/C++ names of the RammsBridgeReceiver functions the bridge needs
# to call, used to auto-resolve each one's *current* preset + DisplayName
# (see UnrealRemoteWebsocket.resolve_functions) -- UE's Remote Control HTTP
# API routes a call by DisplayName/Label, which the UI team can rename at
# any time, but UnderlyingFunction.Name (the bare UFUNCTION name) is not
# renameable from the Remote Control UI, so it's the stable key to match
# against.
RESOLVED_FUNCTION_CPP_NAMES = frozenset(
    {
        "UpdateDetectedObjects",
        "UpdateWorldState",
        "PollUIEvents",
        "UpdatePanel",
        "OpenCameraFeed",
        "CloseCameraFeed",
        # Confirmed directly against a live UE instance (GET
        # /remote/preset/RCPS -- the "UI" group, owned by the
        # RammsSkeletalPose component) -- not a guess like the earlier
        # "SetJoints"/"setJoints" placeholder this replaced. Its
        # parameter key ("Values", a flat array) was also confirmed live
        # via a direct /remote/object/call -- a 53-value array round-trips
        # correctly as doubles, so the TArray<float> deserialization bug
        # its own description warns about doesn't affect this bridge
        # (Python floats already serialize as plain JSON numbers, which UE
        # parses as the double this UFUNCTION actually declares).
        "SetAllJointTargets",
    }
)


def _is_empty_poll_events_response(command: dict) -> bool:
    """True if ``command`` is a PollUIEvents response shaped like
    ``{"ResponseBody": {"ReturnedValues": [{"LatestSequence": N, "Events": []}]}}``
    with no new events -- i.e. a routine, nothing-happened poll result. Used
    to silence the generic WS traffic logging for these (they fire at
    ``ui_event_poll_rate_hz``, ~15/sec, and would otherwise drown out
    everything else in the logs)."""
    body = command.get("ResponseBody")
    if not isinstance(body, dict):
        return False
    returned_values = body.get("ReturnedValues")
    if not returned_values or not isinstance(returned_values, list):
        return False
    result = returned_values[0]
    if not isinstance(result, dict) or "LatestSequence" not in result:
        return False
    return not result.get("Events")


class UnrealRemoteWebsocket:
    """
    Client for the Unreal Engine Remote Control webSocket API.

    Args:
        host: Hostname or IP of the UE instance (default: "127.0.0.1")
        ws_port: WebSocket API port (default: 30020)
    """

    # The resolve_functions() pass in flight, with the connection generation
    # it started on (see resolve_functions).
    _resolve_pass: Optional[tuple[int, "asyncio.Future[dict[str, dict[str, str]]]"]] = None
    _connection_generation = 0

    def __init__(
        self,
        host: str = "127.0.0.1",
        ws_port: int = 30020,
        preset: Optional[str] = None,
        timeout: float = 1.0,
        user_input_callback: Optional[UserInputCallback] = None,
        user_input_property_label: str = "LastUIEventJSON",
        poll_ui_events: bool = True,
        ui_event_poll_rate_hz: float = 15.0,
        # "notify" (default): UI events arrive as preset notifications of
        # UIEventsJson -- nothing is polled. "poll": the PollUIEvents loop
        # below, as before (only if poll_ui_events is also true).
        ui_events_mode: str = "notify",
        # "Poll UIEvents" is the exposed field's Label (UE's Remote Control
        # preset routes resolve a function call against the field's
        # Label/DisplayName, not its bare UFUNCTION name -- see the
        # matching call_function() fixes in ui_bridge_node.py).
        ui_event_poll_function: str = "Poll UIEvents",
        # resolve_functions() reruns at this period, but only until it
        # fully resolves for the *current* WS connection -- a
        # freshly-(re)connected UE can report an exposed function's
        # OwnerObjects as empty for a few seconds until its
        # RammsBridgeReceiver actor finishes BeginPlay and binds, so a
        # single attempt right after connecting can race this and resolve
        # nothing (confirmed live, 2026-11-16). Once resolved, it stays
        # resolved until the next reconnect (e.g. UE restarted with a
        # different build/release that renamed a DisplayName or moved a
        # function to another preset) -- function names don't change while
        # a single UE instance keeps running, so there's no need to keep
        # re-querying UE indefinitely once they're known.
        function_resolve_period_s: float = 5.0,
    ):
        self.base_url = f"ws://{host}:{ws_port}"
        self.loop = asyncio.new_event_loop()
        self.preset = preset
        # Name of the preset property UE's Blueprint exposes its inbound
        # command JSON through. Confirmed with the UI team as
        # "LastUIEventJSON" (not the bridge's originally-documented
        # "UserInput") -- see docs/NODE_INTERFACE.md §5.1.
        #
        # Superseded (per the UI team, 2026-11-04) by the PollUIEvents
        # polling mechanism below -- kept fully intact/running alongside it
        # (not removed) in case it's needed again; if UE never sets this
        # property under the new design, this path is simply a harmless
        # no-op.
        self.user_input_property_label = user_input_property_label
        self.ws_shutdown = False
        self.default_timeout = timeout
        self._response_queue = Queue()  # unused since replies are matched by RequestId; kept for callers
        self._value_change_queue = Queue()  # For unsolicited value changes from UE
        self._send_lock = Lock()  # serialize sends
        # Tunnelled requests awaiting their reply, by the RequestId they were
        # sent with (UE echoes it at the top level of the reply). Lets
        # requests be matched to replies exactly, instead of "the next reply
        # to arrive is mine".
        self._pending_requests: dict[int, asyncio.Future] = {}
        self._next_request_id = 1
        self.ws_client = None
        self.user_input_callback = user_input_callback
        # Only print "GUI connection error"/"GUI disconnected" on the first
        # failed attempt of a disconnected streak -- without this, the retry
        # loop below (reconnect every 3s while UE isn't running) spams one
        # pair of these lines per attempt forever. Reset to False as soon as
        # a connection actually succeeds, so the next genuine disconnect is
        # still reported.
        self._disconnected_logged = False
        # Dedup state so a persistent error condition (e.g. "preset not
        # found" while UE hasn't registered it yet) logs once instead of
        # spamming one line per WS message/poll tick (~15/sec) until it
        # resolves. Reset to None as soon as a 200 response is seen again.
        self._last_logged_error_response = None
        self._last_poll_error_response = None
        # Set (while holding _send_lock) by call_function_and_wait(quiet=True)
        # right before sending, cleared by ws_client_handler as soon as it
        # consumes the one response that pairs with it. Because the lock
        # serializes all senders for the full round trip, the next
        # "ResponseCode" message to arrive is guaranteed to be that quiet
        # call's own response -- lets us suppress it unconditionally
        # (regardless of its ReturnedValues shape), unlike the old
        # shape-only _is_empty_poll_events_response() heuristic, which
        # missed UE's actual bare "ReturnedValues": [] responses and let
        # every single ~10-15Hz PollUIEvents response through.
        self._quiet_response_pending = False

        # -- PollUIEvents (2026-11-04 UI-team design) --------------------
        # UE no longer pushes individual taps as unsolicited property
        # changes; instead it buffers up to the last 16 button_press/
        # object_tapped events behind a monotonic sequence counter, and
        # expects the bridge to poll for them at 10-20Hz via a tunneled
        # "PollUIEvents" Remote Control function call
        # (Parameters={"SinceSequence": <last seq seen>}), each response
        # being {"LatestSequence": N, "Events": ["<json>", ...]} with only
        # events whose seq > SinceSequence included. A LatestSequence lower
        # than our own last-seen value means UE restarted -- reset to 0 (the
        # caller is responsible for re-pushing current panel/object state
        # after a restart; this transport layer only resets its own counter
        # and surfaces the restart via user_input_callback's normal event
        # dispatch is not applicable here, so callers should watch
        # is_connected()/reconnect logging for that instead).
        if ui_events_mode not in UI_EVENTS_MODES:
            logger.warning(f"unknown ui_events_mode {ui_events_mode!r}, using 'notify'")
            ui_events_mode = "notify"
        self.ui_events_mode = ui_events_mode
        self.poll_ui_events = poll_ui_events and ui_events_mode == "poll"
        self.ui_event_poll_rate_hz = ui_event_poll_rate_hz
        self.ui_event_poll_function = ui_event_poll_function
        self.function_resolve_period_s = function_resolve_period_s
        self._last_logged_resolution: Optional[dict[str, dict[str, str]]] = None
        # Bumped by ws_client_handler every time a new WS connection is
        # established -- lets resolve_functions_loop know it's looking at a
        # fresh connection (possibly a different UE build/release) and
        # should retry resolving again, rather than treating the previous
        # connection's already-resolved result as still good forever.
        self._connection_generation = 0
        # Tracks which connection generation _ensure_resolved last ran its
        # own on-demand resolve_functions() attempt for -- without this, a
        # function that never resolves (e.g. UE's project genuinely
        # doesn't expose it) gets re-resolved on *every single call* of
        # whatever hot loop needs it (PollUIEvents at
        # ui_event_poll_rate_hz, ~15Hz by default), hammering UE's preset
        # API and spamming the "could not resolve" warning at that same
        # rate instead of once per function_resolve_period_s via the
        # background loop. One on-demand attempt per generation still
        # closes the original just-reconnected race this was built for.
        self._ensure_resolved_attempted_generation = -1
        self._ui_event_since_sequence = 0
        # Which _connection_generation poll_ui_events_loop has already
        # resynced its baseline against (see that method's docstring) --
        # -1 so the very first connection (process start, generation 1)
        # also gets treated as "new", not just reconnects.
        self._poll_baseline_generation = -1
        # Populated by resolve_functions() (scheduled on every WS (re)connect,
        # which also logs the presets UE has): cpp_name -> {"preset", "display_name",
        # "function", "object_paths"}
        # for each of RESOLVED_FUNCTION_CPP_NAMES actually found exposed (with
        # a non-empty OwnerObjects) in some registered preset.
        self._function_resolution: dict[str, dict[str, Any]] = {}
        # Fallback calls (tunnelled, so UE replies to each) for functions not
        # resolved yet: per function, only the NEWEST call waits here while
        # one is in flight -- see _send_fallback.
        self._fallback_pending: dict[str, tuple[str, dict[str, Any], Optional[str]]] = {}
        self._fallback_in_flight: set[str] = set()
        # Per function, the number of the newest call_resolved_function call:
        # a call that waited (for on-demand discovery) is dropped if a newer
        # one for the same function came meanwhile -- see call_resolved_function.
        self._latest_call: dict[str, int] = {}
        # (cpp_name, connection generation) pairs already warned about.
        self._fallback_warned: set[tuple[str, int]] = set()

        # -- UI events by notification (ui_events_mode="notify") ----------
        # Where UIEventsJson is exposed: {"preset", "label", "object_paths"},
        # from resolve_functions(); None until found.
        self._ui_events_resolution: Optional[dict[str, Any]] = None
        # The highest event seq already handled (or deliberately skipped) on
        # this connection; None until this connection's baseline is known.
        # Events at or below it are never dispatched -- the property carries
        # UE's last 16 events, most of them already seen.
        self._ui_events_cursor: Optional[int] = None
        # Which connection generation the baseline above belongs to.
        self._ui_events_baseline_generation = -1
        # ChangedFields that arrived before UIEventsJson's label was resolved
        # or the baseline was known, re-examined once both are.
        self._early_changed_fields: list[dict[str, Any]] = []

        t = threading.Thread(target=self.start_async_loop, daemon=True)
        t.start()
        asyncio.run_coroutine_threadsafe(self.ws_client_handler(), self.loop)
        asyncio.run_coroutine_threadsafe(self.parse_value_changes(), self.loop)
        asyncio.run_coroutine_threadsafe(self.resolve_functions_loop(), self.loop)
        if self.poll_ui_events:
            asyncio.run_coroutine_threadsafe(self.poll_ui_events_loop(), self.loop)

    async def ws_client_handler(self):
        # uri = "ws://192.168.68.51:30020"
        while not self.ws_shutdown:
            try:
                # max_size=None: a preset description or batch reply can be
                # larger than the websockets library's 1 MiB default.
                async with websockets.connect(self.base_url, max_size=None) as ws:
                    self._on_connected(ws)
                    print("GUI connected.")
                    self._disconnected_logged = False
                    await self.register_preset()  # Register preset on connect
                    print("Preset registration sent.")
                    # Discover functions (and the UI-event baseline) now,
                    # rather than at resolve_functions_loop's next tick.
                    self._wake_resolver()
                    async for message in ws:
                        command = json.loads(message)
                        self._on_ws_message(command, message)
                        if self.ws_shutdown:
                            break
            except Exception as e:
                if not self.ws_shutdown:
                    logger.debug(f"WS receive loop error: {e!r}")
                    if not self._disconnected_logged:
                        print(f"GUI connection error: {e}")
            finally:
                self.ws_client = None
                self._fail_pending_requests("WebSocket disconnected")
                if not self.ws_shutdown:
                    if not self._disconnected_logged:
                        print("GUI disconnected.")
                        self._disconnected_logged = True
                    await asyncio.sleep(3)  # Wait before trying to reconnect

    def _on_connected(self, ws) -> None:
        """What every new WebSocket connection starts from."""
        self.ws_client = ws
        self._connection_generation += 1
        # A new connection (or a restarted UE) needs its own UI-event
        # baseline: see _on_ui_events_value.
        self._ui_events_cursor = None
        self._early_changed_fields = []
        # Where functions live is rediscovered on every connection: a
        # restarted UE can have recreated them at other object paths, and an
        # object.call to a stale path fails with no reply. Until
        # rediscovery, calls take the paced fallback (see _send_fallback).
        self._function_resolution = {}

    def _on_ws_message(self, command: dict, message: str) -> None:
        """Routes one message from UE (runs on the receive loop)."""
        response_code = command.get("ResponseCode")
        is_reply = "ResponseCode" in command
        # A reply to a request of ours: matched by the RequestId it was sent
        # with, which UE echoes.
        if is_reply:
            future = self._pending_requests.pop(command.get("RequestId"), None)
            if future is not None:
                if not future.done():
                    future.set_result(command)
                return
        # Everything else: logged unless it's a quiet or repeated reply.
        is_quiet_response = is_reply and response_code == 200 and self._quiet_response_pending
        if is_reply:
            self._quiet_response_pending = False
        is_routine_poll = _is_empty_poll_events_response(command)
        is_repeated_error = (
            response_code is not None
            and response_code != 200
            and command == self._last_logged_error_response
        )
        if not is_routine_poll and not is_repeated_error and not is_quiet_response:
            logger.debug(f"WS <- {message}")
        if is_reply:
            # A reply nobody is waiting for: a fire-and-forget tunnel call's
            # (call_function, the fallback before resolution), or a request's
            # that timed out. Dropped; every waited request is matched by its
            # RequestId above.
            self._last_logged_error_response = command if response_code != 200 else None
        changed_fields = command.get("ChangedFields")
        if isinstance(changed_fields, list):
            # Every changed field, not only the first: one notification can
            # carry several (UE batches them per notification interval).
            for field in changed_fields:
                if not isinstance(field, dict):
                    continue
                if self._is_ui_events_field(field, command.get("PresetName")):
                    self._on_ui_events_field(field)
                    continue
                if self._ui_events_resolution is None and self.ui_events_mode == "notify":
                    # Can't tell yet whether this is UIEventsJson: look again
                    # once resolve_functions() has found its label.
                    self._early_changed_fields.append(dict(field, _PresetName=command.get("PresetName")))
                    self._early_changed_fields = self._early_changed_fields[-16:]
                self._value_change_queue.put_nowait(field)

    def _wake_resolver(self) -> None:
        event = getattr(self, "_resolve_wakeup", None)
        if event is not None:
            event.set()

    def _fail_pending_requests(self, reason: str) -> None:
        pending, self._pending_requests = self._pending_requests, {}
        for future in pending.values():
            if not future.done():
                future.set_exception(ConnectionError(reason))

    async def http_request(
        self,
        url: str,
        verb: str = "GET",
        body: Optional[dict[str, Any]] = None,
        timeout: Optional[float] = None,
        quiet: bool = False,
    ) -> dict:
        """One request through UE's WS "http" tunnel, awaiting its reply.

        Sent with a ``RequestId`` that UE echoes at the top level of its
        reply, so the reply is matched exactly (no lock, no "next reply is
        mine"). Returns the whole reply: ``RequestId``, ``ResponseCode``,
        ``ResponseBody``."""
        if self.ws_client is None:
            raise RuntimeError("WebSocket is not open")
        request_id = self._next_request_id
        self._next_request_id += 1
        parameters: dict[str, Any] = {"RequestId": request_id, "Url": url, "Verb": verb}
        if body is not None:
            parameters["Body"] = body
        future = asyncio.get_running_loop().create_future()
        self._pending_requests[request_id] = future
        if not quiet:
            logger.debug(f"WS -> http {verb} {url} (RequestId {request_id})")
        try:
            await self.ws_client.send(json.dumps({"MessageName": "http", "Parameters": parameters}))
            return await asyncio.wait_for(future, timeout or self.default_timeout)
        except asyncio.TimeoutError as te:
            raise TimeoutError(f"Timeout waiting for UE's reply to {verb} {url}") from te
        finally:
            self._pending_requests.pop(request_id, None)

    async def batch_requests(
        self, requests: list[tuple[str, str, Optional[dict[str, Any]]]], timeout: Optional[float] = None
    ) -> list[dict]:
        """Several HTTP requests in ONE tunnelled ``/remote/batch`` request,
        so UE sends one reply for all of them. ``requests`` is a list of
        ``(url, verb, body_or_None)``; returns one reply per request, in the
        same order (each with ``ResponseCode`` and ``ResponseBody``; a request
        UE gave no reply for comes back as ``{"ResponseCode": 0}``).

        (UE's WS ``"batch"`` message is no help here: it replies to each
        request in it separately.)"""
        if not requests:
            return []
        wrapped = []
        for index, (url, verb, body) in enumerate(requests):
            entry: dict[str, Any] = {"RequestId": index, "URL": url, "Verb": verb}
            if body is not None:
                entry["Body"] = body
            wrapped.append(entry)
        reply = await self.http_request("/remote/batch", "PUT", {"Requests": wrapped}, timeout=timeout)
        if reply.get("ResponseCode") != 200:
            raise UnrealRemoteError(f"UE refused the batch request: {reply}")
        by_id = {}
        for sub in (reply.get("ResponseBody") or {}).get("Responses", []):
            if isinstance(sub, dict):
                by_id[sub.get("RequestId")] = sub
        return [by_id.get(index, {"ResponseCode": 0}) for index in range(len(requests))]

    async def _send_ws(self, payload: dict[str, Any]) -> bool:
        """Sends one WS message as is; False if not connected."""
        ws = self.ws_client
        if ws is None:
            return False
        await ws.send(json.dumps(payload))
        return True

    async def object_call(
        self, object_path: str, function_name: str, function_parameters: dict[str, Any]
    ) -> bool:
        """Calls ``function_name`` on the object at ``object_path`` with a WS
        ``"object.call"`` message. UE sends NO reply (a failure is only
        logged on UE's side, as a "WebSocket Function call failed" warning),
        so this never adds to UE's outbound queue."""
        return await self._send_ws(
            {
                "MessageName": "object.call",
                "Parameters": {
                    "ObjectPath": object_path,
                    "FunctionName": function_name,
                    "Parameters": function_parameters,
                    "GenerateTransaction": False,
                },
            }
        )

    async def register_preset(self, preset: Optional[str] = None):
        """Subscribes to ``preset``'s notifications (``self.preset`` by
        default): UE then sends ``PresetFieldsChanged`` and the like for it.
        No reply."""
        preset = preset or self.preset
        if preset is None:
            print("No preset specified, skipping registration.")
            return
        if self.ws_client is None:
            print("WebSocket client not connected, cannot register preset.")
            return
        command = {
            "MessageName": "preset.register",
            "Parameters": {
                "PresetName": preset,
            },
        }
        logger.debug(f"WS -> {command}")
        await self.ws_client.send(json.dumps(command))

    async def get_presets(self, timeout=None) -> list[dict]:
        """GET /remote/presets via the WS "http" tunnel; returns UE's full
        list of registered presets (not just their names)."""
        resp = await self.http_request("/remote/presets", "GET", timeout=timeout)
        if resp.get("ResponseCode", 0) != 200:
            raise UnrealRemoteError(
                f"UE responded with error code {resp.get('ResponseCode')}: {resp.get('ResponseBody')}"
            )
        return resp.get("ResponseBody", {}).get("Presets", [])

    async def get_preset(self, name: str, timeout=None) -> dict:
        """GET /remote/preset/<name> via the WS "http" tunnel; returns UE's
        full preset description (exposed functions/properties), for an
        arbitrary preset name -- unlike get_preset_functions_porperties()
        this isn't limited to ``self.preset``."""
        resp = await self.http_request("/remote/preset/" + name, "GET", timeout=timeout)
        if resp.get("ResponseCode", 0) != 200:
            raise UnrealRemoteError(
                f"UE responded with error code {resp.get('ResponseCode')}: {resp.get('ResponseBody')}"
            )
        return resp.get("ResponseBody", {})

    async def get_preset_bodies(self, names: list[str], timeout=None) -> dict[str, dict]:
        """Every preset in ``names`` described, in ONE ``/remote/batch``
        request (one reply from UE, instead of one per preset). Returns
        name -> description, leaving out any preset UE couldn't describe."""
        replies = await self.batch_requests(
            [("/remote/preset/" + name, "GET", None) for name in names], timeout=timeout
        )
        bodies: dict[str, dict] = {}
        for name, reply in zip(names, replies):
            if reply.get("ResponseCode") == 200:
                bodies[name] = reply.get("ResponseBody") or {}
            else:
                logger.warning(f"resolve_functions: failed to GET preset {name!r}: {reply}")
        return bodies

    async def resolve_functions(self) -> dict[str, dict[str, str]]:
        """Runs one discovery pass (``_resolve_functions_pass``), or joins the
        one already in flight on this connection: the background loop and a
        caller's on-demand ``_ensure_resolved`` otherwise both ran a pass at
        the first connect, doubling discovery's replies and reading the UI
        event baseline twice."""
        generation = self._connection_generation
        running = self._resolve_pass
        if running is not None and running[0] == generation and not running[1].done():
            return await asyncio.shield(running[1])
        task = asyncio.ensure_future(self._resolve_functions_pass())
        self._resolve_pass = (generation, task)
        return await asyncio.shield(task)

    async def _resolve_functions_pass(self) -> dict[str, dict[str, str]]:
        """Auto-discovers, across *every* preset UE currently has
        registered (not just ``self.preset``), which preset+DisplayName
        currently exposes each UFUNCTION in ``RESOLVED_FUNCTION_CPP_NAMES``.

        Matches by ``UnderlyingFunction.Name`` (the bare UFUNCTION/C++ name
        -- stable, can't be renamed from the Remote Control UI) rather than
        ``DisplayName``/Label (renameable by the UI team at any time, but
        the name UE's Remote Control HTTP API actually routes a call by --
        see ``call_function``). Only accepts a match whose ``OwnerObjects``
        is non-empty (an exposed function with no bound OwnerObjects can't
        actually be invoked), and records those OwnerObjects' paths, which
        a WS ``"object.call"`` needs. Also finds where ``UIEventsJson`` is
        exposed (for UI events by notification). Describes every preset in
        one ``/remote/batch`` request. Called on every WS (re)connect, so a UE restart/Blueprint reload that moves a
        function to a different preset or renames its DisplayName is
        picked up automatically without a bridge restart.

        Keeps whatever was last resolved if this fails/can't reach UE
        rather than clearing it (same reconnect-resilience philosophy as
        the rest of this class) -- only replaces ``self._function_resolution``
        once a full pass over every preset succeeds."""
        try:
            presets = await self.get_presets()
        except Exception as e:
            logger.warning(f"resolve_functions: failed to list presets: {e!r}")
            return self._function_resolution
        if not presets:
            # UE can legitimately report zero registered presets for a
            # moment (e.g. mid hot-reload/BeginPlay, observed live
            # 2026-12-01 right after a previously-successful resolution),
            # with no exception raised along the way. Treat this exactly
            # like the "failed to list presets" case above -- keep the
            # last-known-good resolution instead of wiping it out, per
            # this method's own documented resilience policy.
            logger.warning("resolve_functions: UE reported zero registered presets -- keeping last resolution")
            return self._function_resolution

        preset_names = [p.get("Name") for p in presets if p.get("Name")]
        if preset_names != getattr(self, "_last_logged_preset_names", None):
            logger.info(f"UE Remote Control presets available: {preset_names}")
            self._last_logged_preset_names = preset_names
        try:
            bodies = await self.get_preset_bodies(preset_names)
        except Exception as e:
            logger.warning(f"resolve_functions: failed to describe presets: {e!r}")
            return self._function_resolution

        resolution: dict[str, dict[str, Any]] = {}
        ui_events: Optional[dict[str, Any]] = None
        for preset_name in preset_names:
            body = bodies.get(preset_name)
            if body is None:
                continue
            preset_body = body.get("Preset", body)
            for group in preset_body.get("Groups", []):
                for entry in group.get("ExposedFunctions", []):
                    if not entry.get("OwnerObjects"):
                        continue
                    underlying = entry.get("UnderlyingFunction") or {}
                    cpp_name = underlying.get("Name")
                    if cpp_name not in RESOLVED_FUNCTION_CPP_NAMES:
                        continue
                    display_name = entry.get("DisplayName")
                    if not display_name:
                        continue
                    existing = resolution.get(cpp_name)
                    if existing is not None and existing["preset"] != preset_name:
                        logger.warning(
                            f"resolve_functions: {cpp_name!r} is exposed in multiple "
                            f"presets ({existing['preset']!r} and {preset_name!r}) -- "
                            f"keeping the first one found ({existing['preset']!r})"
                        )
                        continue
                    resolution[cpp_name] = {
                        "preset": preset_name,
                        "display_name": display_name,
                        # What a WS "object.call" needs: the UFUNCTION's own
                        # name and the objects the preset calls it on.
                        "function": cpp_name,
                        "object_paths": [
                            o.get("Path") for o in entry.get("OwnerObjects", []) if o.get("Path")
                        ],
                    }
                for entry in group.get("ExposedProperties", []):
                    underlying = entry.get("UnderlyingProperty") or {}
                    if underlying.get("Name") != UI_EVENTS_PROPERTY_CPP_NAME or not entry.get("OwnerObjects"):
                        continue
                    if ui_events is not None:
                        continue  # the first preset found wins, as for functions
                    ui_events = {
                        "preset": preset_name,
                        "label": entry.get("DisplayName"),
                        "object_paths": [
                            o.get("Path") for o in entry.get("OwnerObjects", []) if o.get("Path")
                        ],
                    }

        missing = RESOLVED_FUNCTION_CPP_NAMES - resolution.keys()
        if missing:
            logger.warning(
                f"resolve_functions: could not resolve {sorted(missing)} in any "
                "registered preset (checked OwnerObjects non-empty + "
                "UnderlyingFunction.Name match)"
            )
        if resolution != self._last_logged_resolution:
            logger.info(f"resolve_functions: resolved {resolution}")
            self._last_logged_resolution = dict(resolution)
        else:
            logger.debug(f"resolve_functions: resolved {resolution} (unchanged)")
        self._function_resolution = resolution
        if ui_events is not None and ui_events.get("label"):
            if ui_events != self._ui_events_resolution:
                logger.info(f"resolve_functions: UI events from {ui_events}")
            self._ui_events_resolution = ui_events
            if self.ui_events_mode == "notify" and ui_events["preset"] != self.preset:
                # Its notifications only come to clients registered for it.
                await self.register_preset(ui_events["preset"])
        elif self.ui_events_mode == "notify":
            logger.warning(
                f"resolve_functions: no preset exposes {UI_EVENTS_PROPERTY_CPP_NAME!r} with an "
                "owner object -- UI events can't be received (set ui_events_mode='poll' to poll instead)"
            )
        if self.ui_events_mode == "notify":
            await self._ensure_ui_events_baseline()
        return resolution

    async def resolve_functions_loop(self):
        """Resolves once per WS connection, not indefinitely -- UE's
        exposed function DisplayNames/preset locations only change between
        builds/releases, not while a given UE instance keeps running, so
        there's no need to keep re-querying it forever once resolved.

        Retries at ``function_resolve_period_s`` only until fully resolved
        *for the current connection*: a freshly-(re)connected UE can report
        a just-registered preset's exposed functions with an empty
        OwnerObjects for a few seconds until its RammsBridgeReceiver actor
        finishes BeginPlay and binds, so a single attempt right after
        connecting can race this and resolve nothing (confirmed live,
        2026-11-16). Once resolved, goes quiet (no more WS traffic/logging)
        until the next reconnect (``self._connection_generation`` bumps,
        e.g. UE restarted with a different build) triggers a fresh
        resolution attempt. A no-op while disconnected (``ws_client is
        None``)."""
        resolved_generation = -1
        # Set by ws_client_handler on every new connection, so a fresh
        # connection is resolved at once instead of up to a period later.
        self._resolve_wakeup = asyncio.Event()
        while not self.ws_shutdown:
            if self.ws_client is not None and resolved_generation != self._connection_generation:
                try:
                    await self.resolve_functions()
                except Exception as e:
                    logger.debug(f"resolve_functions_loop: {e!r}")
                events_ready = (
                    self.ui_events_mode != "notify"
                    or self._ui_events_baseline_generation == self._connection_generation
                )
                if RESOLVED_FUNCTION_CPP_NAMES <= self._function_resolution.keys() and events_ready:
                    resolved_generation = self._connection_generation
            try:
                await asyncio.wait_for(self._resolve_wakeup.wait(), self.function_resolve_period_s)
            except asyncio.TimeoutError:
                pass
            self._resolve_wakeup.clear()

    async def _ensure_resolved(self, cpp_name: str) -> Optional[dict[str, str]]:
        """Returns the cached resolution for ``cpp_name`` if there is one;
        otherwise actively runs one ``resolve_functions()`` attempt right
        now instead of waiting for ``resolve_functions_loop``'s next
        ``function_resolve_period_s`` tick. Closes the real race observed
        live (2026-11-16): the very first call right after connecting can
        otherwise fire before the background loop's first attempt even
        gets a chance to run, always falling back to a (possibly stale,
        UI-team-renamed) hardcoded DisplayName.

        Only does this *once per connection generation* (tracked via
        ``_ensure_resolved_attempted_generation``) -- a caller in a hot
        loop (e.g. ``poll_ui_events_loop`` at ``ui_event_poll_rate_hz``,
        ~15Hz by default) asking for a function that never resolves (UE's
        project genuinely doesn't expose it) would otherwise re-trigger a
        full ``resolve_functions()`` GET-preset call on every single tick
        forever, hammering UE's preset API and spamming the "could not
        resolve" warning at that same rate instead of leaving further
        retries to the background loop's own period."""
        resolution = self._function_resolution.get(cpp_name)
        if resolution is not None:
            return resolution
        if self._ensure_resolved_attempted_generation == self._connection_generation:
            return None
        self._ensure_resolved_attempted_generation = self._connection_generation
        try:
            await self.resolve_functions()
        except Exception as e:
            logger.debug(f"_ensure_resolved({cpp_name!r}): on-demand resolve failed: {e!r}")
        return self._function_resolution.get(cpp_name)

    def call_resolved_function(
        self,
        cpp_name: str,
        function_parameters: dict[str, Any],
        fallback_display_name: Optional[str] = None,
        fallback_preset: Optional[str] = None,
    ) -> None:
        """Fire-and-forget call of ``cpp_name`` (one of
        ``RESOLVED_FUNCTION_CPP_NAMES``) on the objects the preset that
        exposes it calls it on, as WS ``"object.call"`` messages -- UE
        replies to those with nothing, so these calls never queue replies in
        UE (see the module docstring). If nothing's cached yet, actively
        resolves on demand first (see ``_ensure_resolved``) rather than just
        hoping ``resolve_functions_loop`` got there first. If that still
        finds nothing and a ``fallback_display_name`` is given, falls back to
        a tunnelled preset call by that DisplayName (with ``fallback_preset``
        or ``self.preset``) so a resolution failure doesn't silently drop the
        call -- logs a warning either way so a persistently-unresolved
        function is visible. Runs on ``self.loop`` (fire-and-forget from the
        caller's perspective, same as ``call_function``).

        Each call carries the whole current state, so per function the newest
        call is the one that must land last. The first call on a connection
        can wait for discovery while later ones go out as fallbacks; when it
        resumes, it is dropped if a newer call for the same function came
        meanwhile -- sent then, as an ``object.call`` after the newer fallback,
        it would have left UE on the older state (a panel, a camera feed)
        until that function's next call."""

        async def _do() -> None:
            # Numbered here, in call order: these coroutines start on the loop
            # in the order they were submitted.
            number = self._latest_call[cpp_name] = self._latest_call.get(cpp_name, 0) + 1
            resolution = await self._ensure_resolved(cpp_name)
            if number != self._latest_call.get(cpp_name):
                logger.debug(f"call_resolved_function({cpp_name!r}): superseded while waiting, dropped")
                return
            # From here to the send below nothing awaits, so this call stays the
            # newest: a pending fallback it replaces is older.
            if resolution is not None and resolution.get("object_paths"):
                # Newer than any fallback still waiting for this function.
                self._fallback_pending.pop(cpp_name, None)
                await self._object_call_all(cpp_name, resolution, function_parameters)
                return
            if resolution is not None:
                await self._send_fallback(
                    cpp_name, resolution["display_name"], function_parameters, resolution["preset"]
                )
                return
            if fallback_display_name is not None:
                warned = (cpp_name, self._connection_generation)
                if warned not in self._fallback_warned:
                    self._fallback_warned.add(warned)
                    logger.warning(
                        f"call_resolved_function({cpp_name!r}): not resolved -- falling "
                        f"back to hardcoded DisplayName {fallback_display_name!r} on "
                        f"preset {(fallback_preset or self.preset)!r}, newest call only "
                        "while one is unanswered (logged once per connection)"
                    )
                await self._send_fallback(cpp_name, fallback_display_name, function_parameters, fallback_preset)
                return
            logger.warning(
                f"call_resolved_function({cpp_name!r}): not resolved and no fallback "
                "given -- skipping call"
            )

        asyncio.run_coroutine_threadsafe(_do(), self.loop)

    async def _object_call_all(
        self, cpp_name: str, resolution: dict[str, Any], function_parameters: dict[str, Any]
    ) -> None:
        for object_path in resolution["object_paths"]:
            if not await self.object_call(object_path, resolution.get("function", cpp_name), function_parameters):
                logger.debug(f"call_resolved_function({cpp_name!r}): not connected, dropped")
                return

    async def _send_fallback(
        self,
        cpp_name: str,
        display_name: str,
        function_parameters: dict[str, Any],
        preset: Optional[str],
    ) -> None:
        """A tunnelled preset call for a function that isn't resolved yet,
        kept inside UE's reply budget.

        UE replies to every tunnelled call and writes at most one message per
        frame (24/s on the Jetson). Sent at the callers' rate (40/s detected
        objects, 10/s joints), unresolved calls queued replies faster than UE
        could send them, until the discovery replies that would resolve the
        functions arrived later than their timeout -- after which nothing
        ever resolved on that connection, and UI events never came (measured
        against RammpUI). So per function only one fallback call is
        unanswered at a time, and only the NEWEST call waits behind it: each
        input is the whole current state (objects, joint targets, panel), so
        an intermediate one is not worth UE's bandwidth. Once the function
        resolves, the newest call goes out as ``object.call`` instead."""
        self._fallback_pending[cpp_name] = (display_name, function_parameters, preset)
        if cpp_name in self._fallback_in_flight:
            return  # the sender below takes it when the reply comes
        self._fallback_in_flight.add(cpp_name)
        try:
            while cpp_name in self._fallback_pending:
                display_name, function_parameters, preset = self._fallback_pending.pop(cpp_name)
                resolution = self._function_resolution.get(cpp_name)
                if resolution is not None and resolution.get("object_paths"):
                    await self._object_call_all(cpp_name, resolution, function_parameters)
                    continue
                if self.ws_client is None:
                    logger.debug(f"call_resolved_function({cpp_name!r}): not connected, dropped")
                    self._fallback_pending.pop(cpp_name, None)
                    return
                try:
                    await self.call_function_and_wait(
                        display_name,
                        function_parameters,
                        timeout=FALLBACK_REPLY_TIMEOUT_S,
                        quiet=True,
                        preset=preset,
                    )
                except Exception as e:  # timeout, or the connection went away mid-call
                    logger.debug(f"call_resolved_function({cpp_name!r}): fallback call: {e!r}")
        finally:
            self._fallback_in_flight.discard(cpp_name)

    async def call_resolved_function_and_wait(
        self,
        cpp_name: str,
        function_parameters: dict[str, Any],
        timeout=None,
        quiet: bool = False,
        fallback_display_name: Optional[str] = None,
        fallback_preset: Optional[str] = None,
    ) -> dict:
        """Same as ``call_resolved_function`` but awaits and returns UE's
        response, like ``call_function_and_wait`` -- used by
        ``poll_ui_events_loop`` for ``PollUIEvents``."""
        resolution = await self._ensure_resolved(cpp_name)
        if resolution is not None:
            return await self.call_function_and_wait(
                resolution["display_name"],
                function_parameters,
                timeout=timeout,
                quiet=quiet,
                preset=resolution["preset"],
            )
        if fallback_display_name is not None:
            if not quiet:
                logger.warning(
                    f"call_resolved_function_and_wait({cpp_name!r}): not resolved -- "
                    f"falling back to hardcoded DisplayName "
                    f"{fallback_display_name!r} on preset {(fallback_preset or self.preset)!r}"
                )
            return await self.call_function_and_wait(
                fallback_display_name,
                function_parameters,
                timeout=timeout,
                quiet=quiet,
                preset=fallback_preset,
            )
        raise UnrealRemoteError(
            f"call_resolved_function_and_wait({cpp_name!r}): not resolved yet and no "
            "fallback given"
        )

    async def send_and_wait(self, parameters, timeout=None):
        """Sends a tunnelled HTTP request via WS without waiting for its
        reply (despite the name, kept for compatibility): UE still sends
        one, which ``_on_ws_message`` drops. Only the fallback path before
        functions are resolved uses this now; see ``http_request`` for a
        request whose reply matters."""
        if self.ws_client is None:
            raise RuntimeError("WebSocket is not open")
        payload = {"MessageName": "http", "Parameters": parameters}
        logger.debug(f"WS -> {payload}")
        await self.ws_client.send(json.dumps(payload))

    async def call_function_and_wait(
        self,
        function_name: str,
        function_parameters: dict[str, Any],
        timeout=None,
        quiet: bool = False,
        preset: Optional[str] = None,
    ) -> dict:
        """Same tunneled HTTP call as ``call_function``, but actually waits
        for and returns UE's response -- used by the PollUIEvents poller,
        which needs the real ``ReturnedValues`` (``LatestSequence``/
        ``Events``), not just a fire-and-forget push like ``call_function``.

        Goes through ``http_request``, so the reply is matched by its
        ``RequestId`` rather than taken as whatever reply comes next.

        ``quiet=True`` (used by ``poll_ui_events_loop``) skips the "WS ->"
        request log -- the poller calls this at ``ui_event_poll_rate_hz``
        (~15/sec), and logging every single poll request would drown out
        everything else; the response is still logged by
        ``ws_client_handler`` whenever it actually carries new events.
        """
        return await self.http_request(
            "/remote/preset/" + (preset or self.preset) + "/function/" + function_name,
            "PUT",
            {"Parameters": function_parameters, "GenerateTransaction": False},
            timeout=timeout,
            quiet=quiet,
        )

    async def poll_ui_events_loop(self):
        """Background loop (2026-11-04 UI-team design): polls UE's
        ``PollUIEvents`` Remote Control function at ``ui_event_poll_rate_hz``
        and dispatches each returned event string to ``user_input_callback``
        exactly like the legacy property-watch path (``parse_value_changes``)
        does -- so downstream dispatch code needs no changes to consume
        events from either transport.

        Starts at ``SinceSequence=0``, but the very first poll of each new
        connection (a fresh process start, or any WS reconnect -- i.e.
        whenever ``self._connection_generation`` has advanced past the
        generation this loop last resynced against) is treated as a
        baseline-only resync: UE's own last-~16-event ring buffer isn't
        cleared across a reconnect/our own restart, so naively asking
        ``SinceSequence=0`` there would hand back whatever stale taps/
        button-presses UE still has buffered from *before* this connection
        even existed, and nothing downstream (``_try_resolve_active_input_
        goal``) checks event age/``seq`` -- it would just get matched
        against whatever ``RequestUserInput`` goal happens to be active
        right now, a silent stale-input replay bug. Instead, that first
        poll only adopts UE's current ``LatestSequence`` as our own cursor
        and discards whatever ``Events`` came with it, exactly like any
        other reconnect: the caller is responsible for re-pushing current
        panel/object state, not the backlog of old input.

        On every later poll within the same connection generation,
        ``SinceSequence`` always carries the last ``LatestSequence``
        received, and a ``LatestSequence`` lower than that (UE itself
        restarted mid-connection, e.g. a hot-reload) resets the cursor to 0
        the same way."""
        period = 1.0 / self.ui_event_poll_rate_hz
        while not self.ws_shutdown:
            if self.ws_client is None or self.preset is None:
                await asyncio.sleep(period)
                continue
            is_first_poll_of_generation = self._poll_baseline_generation != self._connection_generation
            try:
                resp = await self.call_resolved_function_and_wait(
                    "PollUIEvents",
                    {"SinceSequence": self._ui_event_since_sequence},
                    quiet=True,
                    fallback_display_name=self.ui_event_poll_function,
                )
            except Exception as e:
                logger.debug(f"PollUIEvents error: {e!r}")
                await asyncio.sleep(period)
                continue

            if resp.get("ResponseCode", 0) != 200:
                if resp != self._last_poll_error_response:
                    logger.debug(f"PollUIEvents non-200 response: {resp}")
                    self._last_poll_error_response = resp
                await asyncio.sleep(period)
                continue
            self._last_poll_error_response = None

            returned_values = resp.get("ResponseBody", {}).get("ReturnedValues", [])
            result = returned_values[0] if returned_values else {}
            latest_sequence = result.get("LatestSequence", self._ui_event_since_sequence)
            events = result.get("Events", [])

            if is_first_poll_of_generation:
                if events:
                    logger.info(
                        f"PollUIEvents: new connection (generation {self._connection_generation}) -- "
                        f"discarding {len(events)} buffered event(s) from before this connection and "
                        f"resyncing SinceSequence to UE's current LatestSequence ({latest_sequence})"
                    )
                self._ui_event_since_sequence = latest_sequence
                self._poll_baseline_generation = self._connection_generation
                await asyncio.sleep(period)
                continue

            if latest_sequence < self._ui_event_since_sequence:
                logger.info(
                    "PollUIEvents: LatestSequence went backwards "
                    f"({latest_sequence} < {self._ui_event_since_sequence}) -- "
                    "UE restarted, resetting SinceSequence to 0"
                )
                self._ui_event_since_sequence = 0
            else:
                self._ui_event_since_sequence = latest_sequence

            for event_json in events:
                logger.debug(f"UI event via PollUIEvents: {event_json}")
                if self.user_input_callback is not None:
                    self.user_input_callback(event_json)

            await asyncio.sleep(period)

    # -- UI events by notification (ui_events_mode="notify") --------------

    def _is_ui_events_field(self, field: dict[str, Any], preset_name: Optional[str]) -> bool:
        """Whether a ``ChangedFields`` entry is the resolved UIEventsJson."""
        resolution = self._ui_events_resolution
        if resolution is None or self.ui_events_mode != "notify":
            return False
        if field.get("PropertyLabel") != resolution.get("label"):
            return False
        return not preset_name or preset_name == resolution.get("preset")

    def _on_ui_events_field(self, field: dict[str, Any]) -> None:
        if self._ui_events_cursor is None:
            # This connection's baseline isn't known yet: held until it is
            # (see _ensure_ui_events_baseline).
            preset = (self._ui_events_resolution or {}).get("preset")
            self._early_changed_fields.append(dict(field, _PresetName=preset))
            self._early_changed_fields = self._early_changed_fields[-16:]
            return
        self._on_ui_events_value(field.get("PropertyValue"))

    @staticmethod
    def _parse_ui_events_value(value: Any) -> Optional[tuple[int, list[dict[str, Any]]]]:
        """``UIEventsJson``'s value -> ``(latest_seq, events)``, each event a
        dict with an int ``seq``; None if it isn't that shape."""
        try:
            data = json.loads(value) if isinstance(value, str) else value
        except (TypeError, ValueError):
            return None
        if not isinstance(data, dict) or not isinstance(data.get("latest_seq"), (int, float)):
            return None
        events = []
        for event in data.get("events") or []:
            if isinstance(event, dict) and isinstance(event.get("seq"), (int, float)):
                events.append(dict(event, seq=int(event["seq"])))
        return int(data["latest_seq"]), events

    def _on_ui_events_value(self, value: Any) -> None:
        """Dispatches the events in one ``UIEventsJson`` value that this
        connection hasn't handled yet, oldest first.

        The value holds UE's last 16 events, not just the newest one, so
        events UE coalesced into one notification (several taps within one
        notification interval) all arrive, and only those above the cursor
        are new."""
        parsed = self._parse_ui_events_value(value)
        if parsed is None:
            logger.warning(f"UIEventsJson: ignoring a value that isn't {{latest_seq, events}}: {value!r}")
            return
        latest, events = parsed
        cursor = self._ui_events_cursor if self._ui_events_cursor is not None else latest
        if latest < cursor:
            # UE's bridge started over (its level reloaded) without the
            # WebSocket dropping: everything it now holds is new.
            logger.info(
                f"UIEventsJson: latest_seq went backwards ({latest} < {cursor}) -- "
                "UE's event sequence restarted, taking its events as new"
            )
            cursor = 0
        new_events = sorted((e for e in events if e["seq"] > cursor), key=lambda e: e["seq"])
        if new_events and new_events[0]["seq"] > cursor + 1 and cursor > 0:
            logger.warning(
                f"UIEventsJson: events {cursor + 1}..{new_events[0]['seq'] - 1} are gone "
                "(more events between two notifications than UE keeps)"
            )
        self._ui_events_cursor = max(cursor, latest)
        for event in new_events:
            event_json = json.dumps(event)
            logger.debug(f"UI event via UIEventsJson: {event_json}")
            if self.user_input_callback is not None:
                self.user_input_callback(event_json)

    async def _read_ui_events_latest_seq(self) -> Optional[int]:
        """UE's current ``latest_seq``: from ``UIEventsJson``'s value, else
        from one PollUIEvents call; None if neither works."""
        resolution = self._ui_events_resolution
        if resolution is not None:
            try:
                reply = await self.http_request(
                    f"/remote/preset/{resolution['preset']}/property/{resolution['label']}", "GET"
                )
                if reply.get("ResponseCode") == 200:
                    for entry in (reply.get("ResponseBody") or {}).get("PropertyValues", []):
                        parsed = self._parse_ui_events_value(entry.get("PropertyValue"))
                        if parsed is not None:
                            return parsed[0]
            except Exception as e:
                logger.debug(f"UIEventsJson baseline: property read failed: {e!r}")
        poll = self._function_resolution.get("PollUIEvents")
        if poll is not None:
            try:
                reply = await self.call_function_and_wait(
                    poll["display_name"], {"SinceSequence": 2**31 - 1}, quiet=True, preset=poll["preset"]
                )
                values = (reply.get("ResponseBody") or {}).get("ReturnedValues") or [{}]
                if reply.get("ResponseCode") == 200 and "LatestSequence" in values[0]:
                    return int(values[0]["LatestSequence"])
            except Exception as e:
                logger.debug(f"UIEventsJson baseline: PollUIEvents failed: {e!r}")
        return None

    async def _ensure_ui_events_baseline(self) -> None:
        """Once per connection: start the cursor at UE's current
        ``latest_seq``, so the events UE still holds from before this
        connection (a previous bridge run's taps) aren't replayed into
        whatever goal is active now. Events that arrived while this was being
        read are then looked at again, and only newer ones dispatched."""
        if self.ui_events_mode != "notify" or self._ui_events_resolution is None:
            return
        generation = self._connection_generation
        if self._ui_events_baseline_generation == generation:
            return
        latest = await self._read_ui_events_latest_seq()
        if generation != self._connection_generation:
            return  # reconnected meanwhile: the new connection does its own
        if self._ui_events_baseline_generation == generation:
            return  # set while this read was in flight; moving it now would replay or skip events
        if latest is None:
            logger.warning("UIEventsJson: couldn't read UE's current latest_seq -- will retry")
            return
        self._ui_events_cursor = latest
        self._ui_events_baseline_generation = generation
        logger.info(f"UIEventsJson: listening for UI events after seq {latest}")
        early, self._early_changed_fields = self._early_changed_fields, []
        for field in early:
            if not self._is_ui_events_field(field, field.get("_PresetName")):
                continue
            # UE sends a notification with the value at sending time, in the
            # same order as its replies, so one that arrived before the
            # baseline's reply holds nothing newer than the baseline. One
            # with a LOWER latest_seq is simply older -- not UE's sequence
            # restarting, which _on_ui_events_value would take it for and
            # replay every event it holds.
            parsed = self._parse_ui_events_value(field.get("PropertyValue"))
            if parsed is None or parsed[0] <= self._ui_events_cursor:
                continue
            self._on_ui_events_value(field.get("PropertyValue"))

    def call_function(
        self,
        function_name: str,
        function_parameters: dict[str, Any],
        preset: Optional[str] = None,
    ):
        Parameters = {
            "Url": "/remote/preset/" + (preset or self.preset) + "/function/" + function_name,
            "Verb": "PUT",
            # Body shape matches UE's Remote Control HTTP API exactly as
            # confirmed/tested by the UI team (capitalized "Parameters" +
            # explicit "GenerateTransaction": false) -- this is the same
            # body UE's WS "http" tunnel hands to its internal HTTP
            # handler, so it must match a direct-HTTP PUT byte-for-byte.
            "Body": {
                "Parameters": function_parameters,
                "GenerateTransaction": False,
            },
        }
        logger.debug(f"call_function({function_name!r}, {function_parameters})")
        try:
            asyncio.run_coroutine_threadsafe(self.send_and_wait(Parameters), self.loop)
            # resp = asyncio.run_coroutine_threadsafe(
            #     self.send_and_wait(Parameters), self.loop
            # ).result()
            # if resp.get("ResponseCode", 0) != 200:
            #     raise UnrealRemoteError(
            #         f"UE responded with error code {resp.get('ResponseCode')}: {resp.get('Body')}"
            #     )
            # # print(resp.get("ResponseBody", {}))
            # return resp.get("ResponseBody", {})
        except Exception as e:
            logger.error(
                f"Error calling function {function_name} with parameters {function_parameters}: {e}"
            )
            raise

    def get_preset_functions_porperties(self):
        try:
            resp = asyncio.run_coroutine_threadsafe(
                self.http_request("/remote/preset/" + self.preset, "GET"), self.loop
            ).result()
            if resp.get("ResponseCode", 0) != 200:
                raise UnrealRemoteError(
                    f"UE responded with error code {resp.get('ResponseCode')}: {resp.get('Body')}"
                )
            print(resp.get("ResponseBody", {}))
            return resp.get("ResponseBody", {})
        except Exception as e:
            logger.error(f"Error getting preset functions and properties: {e}")
            raise

    def start_async_loop(self):
        asyncio.set_event_loop(self.loop)
        self.loop.run_forever()

    async def parse_value_changes(self):
        while not self.ws_shutdown:
            # wait for queue to have items, but with timeout so we can check for shutdown
            try:
                changes = await asyncio.wait_for(
                    self._value_change_queue.get(), timeout=1.0
                )
                changes_json = (
                    json.loads(changes) if isinstance(changes, str) else changes
                )

                if (
                    "PropertyLabel" in changes_json and "PropertyValue" in changes_json
                ) and changes_json.get("PropertyLabel") == self.user_input_property_label:
                    if self.user_input_callback is not None:
                        self.user_input_callback(changes_json.get("PropertyValue"))
                    # print(f"Userinput: {changes_json.get('PropertyValue')}")
            except asyncio.TimeoutError:
                pass

    def __repr__(self) -> str:
        return f"UnrealRemote('{self.base_url}')"

    def is_connected(self) -> bool:
        return self.ws_client is not None

    def shutdown(self):
        self.ws_shutdown = True
        if self.ws_client is not None:
            asyncio.run_coroutine_threadsafe(self.ws_client.close(), self.loop)
