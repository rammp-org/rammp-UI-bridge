"""Mock UE: a web-page-driven stand-in for Unreal Engine's Remote Control
WebSocket server, for exercising ``ui_bridge_node`` without a real UE
project running.

Protocol notes (mirrors ``unreal_remote_websocket/__init__.py``, the
bridge's own client for this same protocol -- read that file first if this
needs updating):

- ``ui_bridge_node`` CONNECTS OUT to this process (``ws://host:ws_port``,
  default ``127.0.0.1:30020``) -- so this mock is the WebSocket *server*,
  playing UE's role.
- On connect it sends
  ``{"MessageName": "preset.register", "Parameters": {"PresetName": ...}}``
  -- accepted unconditionally here, any preset name is fine.
- It then discovers the preset the way it does against UE: ``GET
  /remote/presets`` and one ``PUT /remote/batch`` of ``GET
  /remote/preset/<name>``, both through the WS ``"http"`` tunnel with a
  ``RequestId`` this mock echoes, as UE does. The preset this mock describes
  (``RCPS``) exposes RammsBridgeReceiver's functions and its
  ``UIEventsJson`` property, with owner object paths shaped like Map_UI's.
- Inputs from the bridge arrive as WS ``"object.call"`` messages
  (``{"ObjectPath": ..., "FunctionName": ..., "Parameters": {...}}``), which
  get no reply, as in UE; a tunnelled preset function call (the bridge's
  fallback before discovery) is handled too, and replied to. Recognized
  functions: ``UpdatePanel``, ``UpdateDetectedObjects``,
  ``UpdateWorldState``, ``SetAllJointTargets``, ``OpenCameraFeed``,
  ``CloseCameraFeed``, ``PollUIEvents`` -- see
  ``MockUEServer._on_function_call``. Anything else is still logged (not
  dropped silently) so a newly-added bridge function shows up here.
- "User input" flows the other way as UE sends it: the event goes into a
  buffer of the last 16 (``{"latest_seq": N, "events": [{..., "seq": n}]}``),
  which is ``UIEventsJson``'s value, and a ``PresetFieldsChanged``
  notification carries the new value -- see ``docs/USER_INPUT_JSON_SCHEMA.md``
  section 5 for the ``event_type`` schema
  (``{"event_type": "object_tapped", "instance_id": ..., ...}`` /
  ``{"event_type": "button_press", "button_id": ...}``). ``PollUIEvents``
  answers from the same buffer, for ``ue_ui_events_mode:=poll``.

Deliberately NOT implemented: the separate RMSS video-streaming TCP channel
(``StreamSender`` in ``ui_bridge_node.py``) -- out of scope for this
control-channel mock; the web page simply doesn't show a camera feed.

Usage::

    python3 -m rammp_ui_bridge.mocks.mock_ue
    # or, once colcon-built:
    ros2 run rammp_ui_bridge mock_ue

Then point a browser at http://127.0.0.1:8000/ (both ports configurable via
--ws-port/--http-port) while ``ui_bridge_node`` is running with its default
``ue_host``/``ue_ws_port`` (``127.0.0.1:30020``) -- no bridge-side parameter
changes needed.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Optional

import websockets

_DEFAULT_WS_PORT = 30020
_DEFAULT_HTTP_PORT = 8000


class _State:
    """Everything the web page needs to render, guarded by a plain lock
    since it's touched from both the asyncio thread (WS messages) and the
    HTTP server's worker threads (button presses, page polling)."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.connected = False
        self.panel: dict[str, Any] = {"title": "", "message": "(no panel yet)", "buttons": []}
        self.objects: list[dict[str, Any]] = []
        self.selected_instance_id = ""
        self.world_state: dict[str, Any] = {}
        self.arm_joint_states: dict[str, Any] = {}
        self.log: list[str] = []

    def note(self, line: str) -> None:
        with self.lock:
            self.log.append(line)
            self.log = self.log[-50:]

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            return {
                "connected": self.connected,
                "panel": self.panel,
                "objects": self.objects,
                "selected_instance_id": self.selected_instance_id,
                "world_state": self.world_state,
                "arm_joint_states": self.arm_joint_states,
                "log": list(self.log),
            }


_PRESET = "RCPS"
_RECEIVER_PATH = "/Game/Maps/Map_UI.Map_UI:PersistentLevel.RammsBridgeReceiver_1"
_POSE_PATH = "/Game/Maps/Map_UI.Map_UI:PersistentLevel.BP_RAMMP_RemoteDisplay_LeftArm_C_1.RammsSkeletalPose"
# UFUNCTION name -> (DisplayName, owner object path), as RCPS exposes them.
_FUNCTIONS = {
    "UpdatePanel": ("Update Panel", _RECEIVER_PATH),
    "UpdateDetectedObjects": ("Update Detected Objects", _RECEIVER_PATH),
    "UpdateWorldState": ("Update World State", _RECEIVER_PATH),
    "OpenCameraFeed": ("Open Camera Feed", _RECEIVER_PATH),
    "CloseCameraFeed": ("Close Camera Feed", _RECEIVER_PATH),
    "PollUIEvents": ("Poll UIEvents", _RECEIVER_PATH),
    "SetAllJointTargets": ("Set All Joint Targets", _POSE_PATH),
}
_UI_EVENTS_LABEL = "UIEvents Json"
_MAX_RECENT_EVENTS = 16


def _owner(path: str) -> dict[str, str]:
    return {"Name": path.rsplit(".", 1)[-1], "Class": "", "Path": path}


def _preset_description(bound: bool = True) -> dict[str, Any]:
    """What UE's GET /remote/preset/RCPS says, cut down to what the bridge reads.

    ``bound=False`` is UE before the receiver's BeginPlay: every entry is
    there, but with no OwnerObjects."""
    def owners(path: str) -> list[dict[str, str]]:
        return [_owner(path)] if bound else []

    return {
        "Preset": {
            "Name": _PRESET,
            "Groups": [
                {
                    "Name": "Default",
                    "ExposedFunctions": [
                        {
                            "DisplayName": display_name,
                            "UnderlyingFunction": {"Name": cpp_name},
                            "OwnerObjects": owners(path),
                        }
                        for cpp_name, (display_name, path) in _FUNCTIONS.items()
                    ],
                    "ExposedProperties": [
                        {
                            "DisplayName": _UI_EVENTS_LABEL,
                            "UnderlyingProperty": {"Name": "UIEventsJson", "Type": "FString"},
                            "OwnerObjects": owners(_RECEIVER_PATH),
                        }
                    ],
                }
            ],
        }
    }


class MockUEServer:
    """Owns the asyncio event loop and the current bridge connection; the
    HTTP thread schedules sends onto this loop via
    ``run_coroutine_threadsafe`` -- the same pattern
    ``UnrealRemoteWebsocket`` (the real client side of this protocol) uses
    for the opposite direction."""

    def __init__(self, state: _State, frame_rate: Optional[float] = None, receiver_bound_after_s: float = 0.0) -> None:
        """``frame_rate``: send at most one message per frame, as UE's
        WebSocket server does (it writes one queued message per client per
        tick; the queue has no limit) -- None sends at once. Lets a test see
        replies queue up the way they do in UE. ``receiver_bound_after_s``:
        for that long after starting, report the preset's entries with no
        OwnerObjects and answer UIEventsJson reads with 404, as UE does
        before the RammsBridgeReceiver's BeginPlay."""
        self.state = state
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self._ws: Any = None
        self.frame_rate = frame_rate
        self.receiver_bound_after_s = receiver_bound_after_s
        self._started = time.monotonic()
        self._outbox: list[tuple[Any, str]] = []
        self.max_outbox = 0  # the longest the paced queue got
        # RammsBridgeSubsystem's event buffer: the last 16 events, by seq.
        self._sequence = 0
        self._recent_events: list[dict[str, Any]] = []

    async def _handler(self, ws) -> None:
        # Single-client assumption (one bridge at a time) matches the real
        # UE <-> bridge relationship; a second connection simply replaces
        # the first as "current".
        self._ws = ws
        self.state.connected = True
        self.state.note("UE client connected")
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except (TypeError, ValueError):
                    self.state.note(f"ignoring non-JSON message: {raw!r}")
                    continue
                await self._on_message(ws, msg)
        finally:
            if self._ws is ws:
                self._ws = None
                self.state.connected = False
                self.state.note("UE client disconnected")

    async def _on_message(self, ws, msg: dict[str, Any]) -> None:
        name = msg.get("MessageName")
        params = msg.get("Parameters", {}) or {}
        if name == "preset.register":
            self.state.note(f"preset.register: '{params.get('PresetName', '')}' (accepted)")
            return
        if name == "object.call":
            # No reply, as in UE.
            function_name = params.get("FunctionName", "")
            self._on_function_call(function_name, params.get("Parameters", {}) or {})
            return
        if name != "http":
            self.state.note(f"unrecognized MessageName: {name!r}")
            return
        code, body = self._http(params.get("Url", ""), params.get("Verb", "GET"), params.get("Body") or {})
        # UE echoes the request's RequestId (-1 without one) at the top level.
        reply = {"RequestId": params.get("RequestId", -1), "ResponseCode": code, "ResponseBody": body}
        await self._send(ws, json.dumps(reply))

    def receiver_bound(self) -> bool:
        return time.monotonic() - self._started >= self.receiver_bound_after_s

    async def _send(self, ws, text: str) -> None:
        if not self.frame_rate:
            await ws.send(text)
            return
        self._outbox.append((ws, text))
        self.max_outbox = max(self.max_outbox, len(self._outbox))

    async def _pace(self) -> None:
        """One queued message per frame, like UE's WebSocket server."""
        while True:
            await asyncio.sleep(1.0 / self.frame_rate)
            if self._outbox:
                ws, text = self._outbox.pop(0)
                try:
                    await ws.send(text)
                except Exception:
                    pass  # that connection is gone

    def _http(self, url: str, verb: str, body: dict[str, Any]) -> tuple[int, Any]:
        """The few Remote Control HTTP routes the bridge uses."""
        if url == "/remote/presets":
            return 200, {"Presets": [{"Name": _PRESET}]}
        if url == "/remote/batch":
            responses = []
            for request in body.get("Requests", []):
                code, sub_body = self._http(request.get("URL", ""), request.get("Verb", "GET"), request.get("Body") or {})
                responses.append({"RequestId": request.get("RequestId"), "ResponseCode": code, "ResponseBody": sub_body})
            return 200, {"Responses": responses}
        if url == f"/remote/preset/{_PRESET}":
            return 200, _preset_description(self.receiver_bound())
        if url == f"/remote/preset/{_PRESET}/property/{_UI_EVENTS_LABEL}":
            if not self.receiver_bound():
                return 404, {"errorMessage": "Unable to resolve the preset field."}
            return 200, {"PropertyValues": [{"ObjectPath": _RECEIVER_PATH, "PropertyValue": self._ui_events_json()}]}
        if "/function/" in url:
            display_name = url.rsplit("/function/", 1)[-1]
            cpp_name = next((c for c, (d, _) in _FUNCTIONS.items() if d == display_name or c == display_name), display_name)
            returned = self._on_function_call(cpp_name, body.get("Parameters", {}) or {})
            return 200, {"ReturnedValues": [returned] if returned is not None else []}
        self.state.note(f"unhandled {verb} {url}")
        return 404, {"errorMessage": f"no route {url}"}

    def _on_function_call(self, function_name: str, params: dict[str, Any]) -> Optional[dict[str, Any]]:
        returned = None
        with self.state.lock:
            if function_name == "UpdatePanel":
                try:
                    self.state.panel = json.loads(params.get("PanelJSON", "{}"))
                except (TypeError, ValueError):
                    self.state.panel = {"title": "", "message": "<malformed panel_json>", "buttons": []}
            elif function_name == "UpdateDetectedObjects":
                try:
                    detected = json.loads(params.get("DetectedObjectsJSON", "{}"))
                except (TypeError, ValueError):
                    detected = {}
                self.state.objects = detected.get("objects", [])
                self.state.selected_instance_id = detected.get("selected_instance_id", "")
            elif function_name == "UpdateWorldState":
                try:
                    self.state.world_state = json.loads(params.get("WorldStateJSON", "{}"))
                except (TypeError, ValueError):
                    self.state.world_state = {}
            elif function_name == "SetAllJointTargets":
                self.state.arm_joint_states = {"values": params.get("Values", [])}
            elif function_name == "PollUIEvents":
                since = int(params.get("SinceSequence", 0))
                returned = {
                    "LatestSequence": self._sequence,
                    "Events": [json.dumps(e) for e in self._recent_events if e["seq"] > since],
                }
            # else (OpenCameraFeed, CloseCameraFeed, anything new): logged below.
        if function_name != "PollUIEvents":
            self.state.note(f"{function_name}({json.dumps(params)[:200]})")
        return returned

    def _ui_events_json(self) -> str:
        return json.dumps({"latest_seq": self._sequence, "events": self._recent_events})

    def send_user_input(self, command: dict[str, Any]) -> bool:
        """Buffers a UI event the way UE's RammsBridgeSubsystem does and
        sends the ``PresetFieldsChanged`` notification UE sends for
        ``UIEventsJson``. Returns False (and logs, instead of raising) if
        nothing is connected -- a browser button press with no bridge
        attached should fail soft (the event stays buffered, as in UE).

        Callable from any thread (the HTTP page's handler threads, tests):
        the event is posted on the mock's own event loop, so the sequence
        number, the buffer and the notification's place in the outbound
        order all change in one step, as on UE's game thread. Concurrent
        callers would otherwise share a seq or queue snapshots out of
        order."""
        loop = self.loop
        if loop is None or not loop.is_running():
            return self._post_event(command)  # nothing else touches the buffer yet
        try:
            on_loop = asyncio.get_running_loop() is loop
        except RuntimeError:
            on_loop = False
        if on_loop:
            return self._post_event(command)
        return asyncio.run_coroutine_threadsafe(self._post_event_on_loop(command), loop).result(timeout=5.0)

    async def _post_event_on_loop(self, command: dict[str, Any]) -> bool:
        return self._post_event(command)

    def _post_event(self, command: dict[str, Any]) -> bool:
        self._sequence += 1
        event = dict(command, seq=self._sequence)
        self._recent_events = (self._recent_events + [event])[-_MAX_RECENT_EVENTS:]
        ws = self._ws
        if ws is None or self.loop is None:
            self.state.note(f"buffered user input (not connected): {event}")
            return False
        payload = {
            "Type": "PresetFieldsChanged",
            "PresetName": _PRESET,
            "ChangedFields": [
                {"PropertyLabel": _UI_EVENTS_LABEL, "ObjectPath": _RECEIVER_PATH, "PropertyValue": self._ui_events_json()}
            ],
        }
        # On the loop: queued now, so notifications keep the order of their seqs.
        asyncio.ensure_future(self._send(ws, json.dumps(payload)))
        self.state.note(f"sent user input: {event}")
        return True

    async def serve_forever(self, host: str, port: int) -> None:
        self.loop = asyncio.get_running_loop()
        self._started = time.monotonic()
        if self.frame_rate:
            asyncio.ensure_future(self._pace())
        async with websockets.serve(self._handler, host, port, max_size=None):
            self.state.note(f"mock UE listening on ws://{host}:{port}")
            await asyncio.Future()  # run until cancelled


_PAGE = """<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>Mock UE</title>
<style>
  body { font-family: sans-serif; max-width: 700px; margin: 2rem auto; }
  #status { padding: 0.5rem; border-radius: 4px; margin-bottom: 1rem; }
  .connected { background: #d4f7d4; }
  .disconnected { background: #f7d4d4; }
  button { margin: 0.25rem; padding: 0.5rem 1rem; cursor: pointer; }
  button.warning { background: #ffe9a8; }
  button.error { background: #ffb3b3; }
  #objects button { background: #dbe9ff; }
  #objects button.selected { outline: 2px solid #2a6df4; }
  #progress-wrap { display: none; margin: 0.5rem 0; }
  #progress-bar { width: 100%; height: 1.2rem; }
  #progress-label { font-size: 0.8rem; color: #555; }
  #log { font-family: monospace; font-size: 0.8rem; background: #111; color: #0f0;
         padding: 0.5rem; height: 160px; overflow-y: auto; white-space: pre-wrap; }
</style>
</head>
<body>
  <h2>Mock UE -- rammp-UI-bridge control page</h2>
  <div id="status">connecting...</div>
  <h3 id="panel-title"></h3>
  <p id="panel-message"></p>
  <div id="progress-wrap">
    <progress id="progress-bar" max="1" value="0"></progress>
    <div id="progress-label"></div>
  </div>
  <div id="buttons"></div>
  <h3>Detected objects</h3>
  <div id="objects"></div>
  <h3>Log</h3>
  <div id="log"></div>

<script>
async function poll() {
  try {
    const r = await fetch('/api/state');
    const s = await r.json();
    const status = document.getElementById('status');
    status.textContent = s.connected ? 'ui_bridge_node: CONNECTED' : 'ui_bridge_node: not connected';
    status.className = s.connected ? 'connected' : 'disconnected';

    document.getElementById('panel-title').textContent = s.panel.title || '';
    document.getElementById('panel-message').textContent = s.panel.message || '';

    const progressWrap = document.getElementById('progress-wrap');
    const p = s.panel.progress;
    if (p) {
      progressWrap.style.display = 'block';
      // p.pct is a 0.0-1.0 fraction (matches UE's native ProgressBar.Percent).
      document.getElementById('progress-bar').value = p.pct;
      document.getElementById('progress-label').textContent =
        p.phase + ': ' + Math.round(p.pct * 100) + '% -- ' + (p.message || '');
    } else {
      progressWrap.style.display = 'none';
    }

    const buttonsDiv = document.getElementById('buttons');
    buttonsDiv.innerHTML = '';
    (s.panel.buttons || []).forEach(b => {
      const el = document.createElement('button');
      el.textContent = b.label;
      el.className = b.style || 'normal';
      el.onclick = () => post('/api/button_press', {button_id: b.button_id});
      buttonsDiv.appendChild(el);
    });

    const objectsDiv = document.getElementById('objects');
    objectsDiv.innerHTML = '';
    (s.objects || []).forEach(o => {
      const el = document.createElement('button');
      el.textContent = o.instance_id + ' (' + o.perception_class + ')';
      if (o.instance_id === s.selected_instance_id) el.classList.add('selected');
      el.onclick = () => post('/api/select_object', {instance_id: o.instance_id, perception_class: o.perception_class});
      objectsDiv.appendChild(el);
    });

    document.getElementById('log').textContent = (s.log || []).join('\\n');
  } catch (e) {
    console.error(e);
  }
}
async function post(url, body) {
  await fetch(url, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
}
setInterval(poll, 500);
poll();
</script>
</body>
</html>
"""


class _Handler(BaseHTTPRequestHandler):
    server: "_HTTPServerWithMock"

    def log_message(self, fmt: str, *args: Any) -> None:
        pass  # silence default stderr access logging -- state.log is the log that matters here

    def do_GET(self) -> None:  # noqa: N802 (BaseHTTPRequestHandler naming)
        if self.path in ("/", ""):
            self._send_html(_PAGE)
        elif self.path == "/api/state":
            self._send_json(self.server.mock.state.snapshot())
        else:
            self.send_error(404)

    def do_POST(self) -> None:  # noqa: N802
        length = int(self.headers.get("Content-Length", 0))
        raw = self.rfile.read(length) if length else b"{}"
        try:
            body = json.loads(raw or b"{}")
        except (TypeError, ValueError):
            self.send_error(400, "malformed JSON body")
            return
        if self.path == "/api/select_object":
            self.server.mock.send_user_input(
                {
                    "event_type": "object_tapped",
                    "instance_id": body.get("instance_id", ""),
                    "perception_class": body.get("perception_class", ""),
                }
            )
            self._send_json({"ok": True})
        elif self.path == "/api/button_press":
            self.server.mock.send_user_input(
                {"event_type": "button_press", "button_id": body.get("button_id", "")}
            )
            self._send_json({"ok": True})
        else:
            self.send_error(404)

    def _send_html(self, html: str) -> None:
        body = html.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, data: Any) -> None:
        body = json.dumps(data).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


class _HTTPServerWithMock(ThreadingHTTPServer):
    def __init__(self, addr: tuple[str, int], handler_cls: type, mock: MockUEServer) -> None:
        super().__init__(addr, handler_cls)
        self.mock = mock


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="bind address for both servers")
    parser.add_argument("--ws-port", type=int, default=_DEFAULT_WS_PORT,
                         help="WebSocket port the bridge connects to (default: bridge's ue_ws_port default)")
    parser.add_argument("--http-port", type=int, default=_DEFAULT_HTTP_PORT,
                         help="HTTP port for the control web page")
    args = parser.parse_args()

    state = _State()
    mock = MockUEServer(state)

    http_server = _HTTPServerWithMock((args.host, args.http_port), _Handler, mock)
    http_thread = threading.Thread(target=http_server.serve_forever, daemon=True)
    http_thread.start()
    print(f"mock UE control page:  http://{args.host}:{args.http_port}/")
    print(f"mock UE websocket:     ws://{args.host}:{args.ws_port}  (point ui_bridge_node's ue_host/ue_ws_port here)")

    try:
        asyncio.run(mock.serve_forever(args.host, args.ws_port))
    except KeyboardInterrupt:
        pass
    finally:
        http_server.shutdown()


if __name__ == "__main__":
    main()
