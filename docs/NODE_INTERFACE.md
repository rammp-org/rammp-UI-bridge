# UI Bridge Node Interface

This document specifies the `rammp_ui_bridge` node's interface:
language-agnostic (applies equally to a Python/`rclpy` or C++/`rclcpp`
implementation). **The bridge calls the Orchestrator for one thing only**,
the Home and gripper buttons (§5.1) -- every caller (the
Orchestrator's own always-open browse session, or an active engine) talks
to it exclusively through `rammp_ui_bridge_interfaces`'s
`RequestUserInput`/`UpdateUserInputPanel` mechanism (§3.1) plus the UE
Remote Control protocol. See `docs/LANGUAGE_DECISION.md` for the
implementation-language question itself.

## 1. Node identity

- Node name: `ui_bridge_node`
- Talks to exactly one UE instance (addressed by host/port/preset
  parameters), plus whichever ROS2 node currently holds the
  `ui_control` arbitration grant (§3.1.1) -- the Orchestrator by default,
  or an active engine while it executes an action. The bridge itself has
  no notion of "the Orchestrator" as a distinct peer: it just serves
  whoever holds the grant, and calls out to it only for the Home and
  gripper buttons (§5.1).

## 2. Parameters

| Name | Type | Default | Meaning |
|---|---|---|---|
| `ue_host` | string | `127.0.0.1` | IP/hostname of the UE instance |
| `ue_ws_port` | int | `30020` | UE Remote Control WebSocket API port |
| `ue_preset` | string | `RCPS` | UE Remote Control preset name to register against (issue #13: the Jetson/robot-deployed UE build exposes `RCPS`, not the older `RCP_RammsBridge`; a name mismatch here doesn't fail loudly -- functions just never resolve, see `resolve_functions()`) |
| `ue_user_input_property_label` | string | `LastUIEventJSON` | Preset property watched by the legacy property-push path (§5.1), kept for older UI builds |
| `ue_ui_events_mode` | string | `notify` | How UI events reach the bridge (§5.1): `notify` -- UE pushes changes of the receiver's `UIEventsJson` property, nothing is polled; `poll` -- the `PollUIEvents` loop below. A launch argument and a key in both sheppy fragments. Use `poll` against the editor's PIE: there the preset watches the editor world's receiver, whose `UIEventsJson` never changes |
| `ue_ui_event_poll_rate_hz` | double (Hz) | `15.0` | How often the bridge calls `PollUIEvents` for buffered taps, in `ue_ui_events_mode:=poll` only (§5.1) |
| `connection_publish_period` | double (seconds) | `1.0` | Interval between connection-status publishes |

## 3. ROS2-facing interfaces

This node is a ROS2 **client only** on two of its three peers (Camera,
Hardware node) -- it never advertises any interface to them. The
exception is §3.1 (and, within it, §3.3's engine camera subscription),
which is two-way: the bridge is a *server* for `RequestUserInput`/
`UpdateUserInputPanel`/`ui_control` arbitration, called by whichever
caller currently holds the grant, and a *client* of that caller's overlay
camera topic while it holds the grant.

- **§3.1 Bridge ↔ active RequestUserInput caller** -- the single, generic
  mechanism every caller (the Orchestrator's own always-open browse
  session, or an engine while it executes an action) uses to push a
  panel/candidate-object list to UE and receive taps back, gated by
  `ui_control` token arbitration. There is no separate, Orchestrator-
  specific command surface anymore -- the Orchestrator talks to the
  bridge exactly the way an engine does.
- **§3.2 Bridge ↔ Camera** -- a *direct* subscription to the scene
  camera's raw RGB/depth topics, for the pixel data actually streamed to
  UE (§5.2.A). This is a camera driver node (e.g. a RealSense node), not
  Perception -- Perception is itself just a consumer of this same feed
  (`Detect.srv`/`StartTracking.srv`'s `image_topic` parameter), not its
  source.
- **§3.3 Bridge ↔ Engine node** -- the engine-specific half of §3.1's
  mechanism: (a) a *direct subscription* to the currently-active engine's
  own camera stream (e.g. a wrist camera, with any interaction
  mask/overlay already rendered into the RGB pixels by the engine
  itself), strictly **additional** to §3.2's scene camera, not a
  replacement for it (§5.2.A); and (b) the engine's use, while it holds
  `ui_control`, of the same `RequestUserInput`/`UpdateUserInputPanel`
  server §3.1 describes -- nothing engine-specific about the protocol
  itself, just about *when* an engine is the caller instead of the
  Orchestrator. See the full design below.
- **§3.4 Bridge ↔ Hardware node** -- a *direct* subscription to
  always-on, hardware-level robot telemetry (arm joint states, chair/base
  speed and status) that exists independent of which engine (if any) is
  currently active, unlike §3.3's per-engine camera.

There is deliberately **no direct Bridge ↔ Perception interface, and no
direct Bridge ↔ Orchestrator interface either** -- every object/panel the
Orchestrator wants shown reaches the bridge through the same
`RequestUserInput`/`UpdateUserInputPanel` calls an engine would use (§3.1);
see the design-decision note there for why.

### 3.1 Bridge ↔ active `RequestUserInput` caller

**Design decision (final): there is exactly one caller-facing mechanism,
used identically by the Orchestrator and by any engine.** Earlier
revisions of this doc described two separate things: a Bridge ↔
Orchestrator control/state surface (`select_object`/`deselect`/`control`/
`execute_action`/`get_detected_objects`, all defined in
`rammp_orchestrator_interfaces` and polled/called directly against the
Orchestrator), and a *separate*, "Orchestrator-bypassing" §3.3.2
mechanism an active engine could use instead. **That split is gone.** The
Orchestrator does not get a privileged interface anymore -- it is simply
the caller that holds `ui_control` (§3.1.1) whenever no engine is
executing, via its own permanently-open `RequestUserInput` goal (a
"browse session", opened at startup and kept alive/refreshed for as long
as it holds the grant). An engine becomes the caller only for the
duration of one `execute_action` run, by acquiring the same grant. The
bridge's own dispatch code (`_try_resolve_active_input_goal`) has always
been caller-agnostic -- it just resolves a UE tap against whichever goal
is currently open -- so unifying the two callers onto one mechanism
required **no bridge-side protocol change**, only retiring the
now-redundant `rammp_orchestrator_interfaces`-based calls this section
used to describe. The bridge has **no dependency on
`rammp_orchestrator_interfaces` at all** as a result -- see
`rammp_ui_bridge_interfaces` for everything in this section instead.

This also means there is no more `get_detected_objects` polling: detected
objects reach UE purely as the `objects` list of whichever
`RequestUserInput` goal is currently active (the Orchestrator's own
browse session normally carries the full, continuously-`sync_objects`-
refreshed world-state object list; an executing engine's goal carries
just its own task-relevant candidates instead) -- see §3.1.1 and §5.2.D.
If no goal is active and a tap doesn't match what the active goal is
offering, the bridge simply logs a warning and drops it (§5.1) -- there
is no other dispatch path to fall back to.

#### 3.1.1 `ui_control` arbitration, and the `RequestUserInput`/`UpdateUserInputPanel` protocol

The bridge hosts a token-gated arbitration resource, **`ui_control`**,
reusing the same `AcquireControl`/`ReleaseControl`/`ControlStatus`
protocol that `rammp_arm_interfaces`/`rammp_base_interfaces` already use
for hardware arbitration (see `rammp_common_interfaces`). Whoever holds
the current token is the sole caller allowed to open/update a
`RequestUserInput` goal:

- `~/ui_control/acquire_control` (`rammp_common_interfaces/AcquireControl`) --
  called with an `owner_id` identifying the caller. Like the hardware-
  arbitration precedent, this call **seizes**: it always succeeds and
  always returns a fresh 16-byte token (or the caller's own
  pre-generated one, see below), even if another owner currently holds
  it -- a stuck/crashed owner can never permanently block a
  correctly-behaving new owner. Two callers in practice:
  - **The Orchestrator**, with `owner_id="rammp_orchestrator"`, at its
    own startup (opening the first browse-session goal) and again every
    time it reclaims control after an engine's `execute_action` goal
    finishes (regardless of outcome) -- the explicit "hand control back"
    step, and a safety net if the engine crashed without releasing.
  - **An engine**, by operational contract via the Orchestrator's own
    `~/acquire_ui_control` proxy (not this endpoint directly -- see
    `rammp-orchestrator/docs/ENGINE_DEVELOPER_GUIDE.md`), around the
    start of a pausable/cancellable `execute_action` run or any other
    time it needs to show its own panel/overlay. It holds the token for
    as long as it owns the live UI (e.g. the whole progress panel,
    including Pause/Cancel, for one `execute_action` goal) and
    releases/lets its own goal end when done. While an execution is in
    progress, the Orchestrator's acquire-proxy endpoints
    (`~/acquire_ui_control`, `~/acquire_arm_control`,
    `~/acquire_base_control`) all inject that one execution's own
    session token (`AcquireControl.Request.token` non-all-zero) instead
    of asking each resource to mint its own -- the bridge grants exactly
    that token when it sees one supplied, so an engine's `ui_control`
    token and its arm/base-control token (echoed back in messages like
    `rammp_arm_interfaces/TwistSetpoint.token`) end up identical for that
    execution.
- `~/ui_control/release_control` (`rammp_common_interfaces/ReleaseControl`) --
  called by the current owner (with its token) when it's done, e.g. from
  an engine's own `hibernate`. Refused (token mismatch) if called by
  anyone else.
- `~/ui_control/status` (`rammp_common_interfaces/ControlStatus`, published
  latched/transient-local) -- current `owner_id`/`generation`/`owned`/
  `rejected_count`, for anyone who wants to observe arbitration state
  without racing to acquire it themselves.

  | Field | Type | Meaning |
  |---|---|---|
  | `arbitration_enabled` | bool | `false` only if the bridge was launched with tokens disabled (a launch-time parameter) -- when `false`, every caller is admitted regardless of token |
  | `estopped` | bool | latched; `true` once an e-stop has engaged -- nothing is admitted while set |
  | `owned` | bool | whether anyone currently holds `ui_control` |
  | `owner_id` | string | the current holder's id, `""` if `owned` is `false` |
  | `generation` | uint64 | bumps on every grant (`AcquireControl` success); **resets to a low number each time `ui_bridge_node` restarts**, since it's purely an in-memory counter -- see below |
  | `rejected_count` | uint64 | commands refused since the bridge process started (diagnostic only) |

  **Consumer-side use beyond simple display (`rammp-orchestrator`'s
  `ui_bridge_client.py`, `_BridgeRestartWatcher`):** because `generation`
  can only ever increase for the lifetime of one bridge process, a client
  that observes it go **backwards** knows for certain it's now talking to
  a brand-new process -- any goal/token it was holding against the old
  process is dead and will never get a response. Every ui_control client
  class (`UiBridgeBrowseSession`/`UiBridgeProgressSession`/
  `UiBridgeInputClient`) subscribes to this topic purely to catch that
  transition and discard stale local state immediately, rather than
  waiting (forever, in the browse session's case) on a result that will
  never arrive. See `rammp-orchestrator`'s `docs/RUNTIME_FLOWS.md`,
  "Recovery from a `ui_bridge_node` crash/restart", for the full
  root-cause writeup.

Once a caller holds a valid token, it uses that same token on every
`RequestUserInput`/`UpdateUserInputPanel` call below -- these two
interfaces are not described per-caller (Orchestrator vs. engine) because
they behave identically either way; only *which* caller currently holds
the token differs.

Lives in `rammp_ui_bridge_interfaces` (bridge-specific, not a generic
Orchestrator concept):

```
# RequestUserInput.action

# goal
string engine_id                                # calling owner's id -- "rammp_orchestrator"
                                                 # for the Orchestrator's own browse session, or
                                                 # an engine's own CapabilityManifest.engine_id
uint8[16] token                                  # must match the current ~/ui_control grant above
string request_json
# JSON object:
#   {
#     "panel_json": str,         # optional, default "" -- InteractionPanel-shaped JSON
#                                # (title/message/buttons/progress/style, §5.2.C) the caller
#                                # wants shown; omitted/"" if this request is object-only
#     "objects": [                # optional, default [] -- candidate objects the user can tap
#                                # (on the scene camera for the Orchestrator's own browse
#                                # session, or on the calling engine's own overlay stream,
#                                # §3.3.1); key omitted entirely if this request is panel-only
#                                # (leave previously-pushed objects untouched) -- an explicit
#                                # "objects": [] instead actively clears whatever was last
#                                # shown (e.g. the Orchestrator's own browse session pushes
#                                # "objects": [] on boot when no engine has registered any
#                                # perception class yet, so UE doesn't keep showing stale
#                                # detections left over from a previous run)
#       {"instance_id": str, "perception_class": str, "box": [x_min, y_min, x_max, y_max],
#        "centroid": [x, y],     # optional -- tap-marker point; derived from box's center
#                                # if omitted, see docs/USER_INPUT_JSON_SCHEMA.md §3
#        "box_norm": [x_min, y_min, x_max, y_max],   # optional -- box normalized to a 0-1
#                                # fraction of the source image's width/height (from
#                                # ObjectDetections.label_image, scene-camera objects only).
#                                # Additive, not currently consumed by the bridge/UE -- the
#                                # pixel-space "box" above remains the one forwarded to UE.
#        "centroid_norm": [x, y], # box_norm's center, same normalization
#        "source": str,         # "scene" or "overlay" -- which video channel `box` is
#                                # relative to, see §5.2.D
#        "pose": {"x":f,"y":f,"z":f,"qx":f,"qy":f,"qz":f,"qw":f},   # optional (issue #7) --
#                                # 3D pose in the scene camera's own frame; forwarded to UE
#                                # as-is (frame="camera"), see §5.2.D and
#                                # docs/USER_INPUT_JSON_SCHEMA.md §3
#        "size": {"x":f,"y":f,"z":f},    # optional -- full box extent, metres
#        "pose_frame_id": str}  # optional, currently unused by this bridge
#     ],
#     "stream_id": str,          # optional -- overrides the top-level stream_id the bridge
#                                # would otherwise infer from objects' own "source" fields
#                                # (§5.2.D); only needed/consulted when "objects" is empty or
#                                # mixes sources, since there's then nothing (or no single
#                                # thing) to infer from. The Orchestrator's own browse
#                                # session always sends "scene" here (its objects are always
#                                # scene-sourced), so even its boot-time "objects": [] push
#                                # tells UE which overlay to clear.
#     "selected_instance_id": str  # optional, default "" -- one of objects' instance_id to
#                                # show as already highlighted when the goal starts
#   }
# (at least one of panel_json / objects must be non-empty)
---
# result
string result_json
# JSON object:
#   {"status": "button", "button_id": str}   # user pressed one of panel_json's buttons
#   {"status": "cancelled"}                  # caller cancelled the goal before that happened
---
# feedback -- sent once per object tap while the goal is still active,
# never after the result above is sent. An object tap does NOT complete
# the goal by itself (see point 3 below).
string feedback_json
# JSON object: {"event_type": "object_tapped", "instance_id": str}, plus,
# when UE sent them: "stream_id": str (an image tap: the camera's stream id,
# e.g. "camera/scene/color"; a 3D-view tap: the object's source, e.g.
# "scene"), "tap_point": [x, y] (where on that camera's image, in pixels of
# its frame) and "image_size": [width, height] (that frame). A tap on a
# camera image away from every offered object is
# {"event_type": "image_tapped", "tap_point", "image_size"} plus "stream_id".
# A tap off everything else, with no pixel at all, is
# {"event_type": "non_object_tapped"} plus "stream_id" if UE sent one.
# See USER_INPUT_JSON_SCHEMA.md §5.
```

```
# UpdateUserInputPanel.srv -- called any number of times while a
# RequestUserInput goal is active, to change what's displayed without
# completing or restarting it (e.g. after an "object_tapped" feedback,
# to update the message and highlight the new selection; or, for the
# Orchestrator's own browse session, every tick, to refresh the
# candidate-object list as world state changes -- see
# `UiBridgeBrowseSession.sync_objects`).

uint8[16] token
string request_json
# JSON object, every key optional -- only present keys are updated, an
# absent key leaves that aspect unchanged:
#   {
#     "panel_json": str,          # replaces the current panel entirely, iff present
#     "objects": [                # replaces the current candidate list entirely, iff present
#       {"instance_id": str, "perception_class": str, "box": [x_min, y_min, x_max, y_max],
#        "centroid": [x, y], "source": str}
#     ],
#     "stream_id": str,          # optional -- same override as RequestUserInput's own
#                                # "stream_id" above, iff present; persists across later
#                                # calls that omit it, until a later call overrides it again
#     "selected_instance_id": str  # highlight this instance_id ("" clears), iff present
#   }
---
bool accepted
string message
```

Each candidate object in `objects` is `{instance_id, perception_class,
box, source}` -- the minimum UE needs to render and hit-test a tappable
box. `box` is empty/omitted when the object currently has no known pixel
position. `source` (`"scene"`/`"overlay"`) tells UE which video channel
`box`'s coordinates are relative to -- the Orchestrator's own browse
session always sends `"scene"` (its objects come from Perception/World
State); an engine's objects default to `"overlay"` (its own camera
stream) but may be `"scene"` per-object instead if the engine reuses
World State boxes rather than publishing its own camera -- so `source` is
caller-supplied per-object, not inferred by the bridge from who the
caller is (§5.2.D).

Bridge behavior while a goal is active:
1. If `request_json`'s `panel_json` is non-empty, push it to UE's
   `InteractionPanel` channel (§5.2.C) immediately -- this **takes over**
   whatever was previously shown there, reverting only once a new
   panel is pushed (by this goal, or by whoever's goal opens next).
2. If `request_json` includes an `objects` key at all (even an empty
   list), push it to UE's `UpdateDetectedObjects` channel (§5.2.D) along
   with `selected_instance_id` (initially `request_json`'s own
   `selected_instance_id`), exactly like any other detected-objects push
   -- tappable the same way. An empty list is a legitimate, intentional
   push (e.g. the Orchestrator's own browse session on boot when no
   engine has registered any perception class yet) that clears whatever
   UE last displayed; only a genuinely **omitted** `objects` key means
   "panel-only, leave objects untouched." The push's top-level
   `stream_id` is the caller's explicit `stream_id` hint if given,
   otherwise inferred from `objects`' own `source` fields (empty string
   if `objects` is empty or mixes sources and no hint was given).
3. **An object tap does not complete the goal.** The user may tap
   several different candidates in a row while deciding; each tap is
   reported to the caller as an `{"event_type": "object_tapped", ...}`
   feedback message instead, and the bridge's own notion of "currently
   highlighted" updates to match. The caller decides what to do about
   each tap -- typically calling `UpdateUserInputPanel` with a
   `selected_instance_id` key to reflect the new choice back to the
   user (and, for the Orchestrator's browse session, a refreshed panel
   showing that object's available actions) -- without the goal ending.
   The goal only completes when UE reports a `button_press` matching one
   of the current panel's `button_id`s (`{"status": "button", ...}`); by
   then the caller already knows (from the feedback stream) which
   object, if any, is selected, and the pressed `button_id` tells it what
   to do with that selection.
4. The caller can cancel the goal at any time (e.g. it no longer needs
   the current input); the bridge then withdraws whatever panel/objects
   it had pushed on the caller's behalf and reports
   `{"status": "cancelled"}`.
5. Only one caller can have a goal active at a time -- a second
   concurrent goal is rejected by the bridge, as is any goal whose
   `token` doesn't match the current `~/ui_control` grant. In practice
   this means: the Orchestrator's own browse-session goal is open
   whenever nothing is executing; the moment an engine acquires
   `ui_control` for an `execute_action` run, the Orchestrator's goal has
   already ended (it released the grant first) and the engine's own goal
   takes its place; once that engine's goal ends (success, failure, or
   cancellation) and the Orchestrator reclaims `ui_control`, it opens a
   fresh browse-session goal reflecting the object's now-current
   available actions (e.g. `close`/`Deselect` after `open` finishes,
   flipping back to `open`/`Deselect` after `close`).

**Verified:** live smoke test (in-process, no real UE) exercising the
full lifecycle -- acquire `~/ui_control` token, send a goal with two
candidate objects, simulate two alternating object taps (each produces
exactly one feedback message, goal stays active), call
`UpdateUserInputPanel` with the right token (accepted) and a wrong token
(rejected), simulate a `button_press` (completes the goal with
`{"status": "button", ...}`), and confirm a second goal with a
stale/wrong token is rejected outright. **Also verified against a real
engine:** `fridge_ui_demo` (`rammp_orchestrator`'s `engine_node`) drives
this path for a real confirm-dialog + held live-progress-panel
`execute_action` flow end to end -- it holds `ui_control` for the whole
`open`/`close` run, confirms via a `RequestUserInput` goal before
starting, and pushes its own live progress panel (Pause/Cancel buttons,
`pct` updates) through `UpdateUserInputPanel` calls. **Also verified for
the Orchestrator's own browse session:** the Orchestrator opens its
browse-session goal at startup, keeps it synced with world state every
tick (`sync_objects`), and reopens it (with a freshly-reclaimed token)
immediately after each engine's `execute_action` run ends -- live-verified
end to end via `mock_ue`'s HTTP API: tap fridge → select → confirm dialog
→ live progress panel → pause genuinely halts `pct` → resume continues →
completion → the Orchestrator's reclaim refreshes the panel to the
object's now-current available actions, with no more direct
Orchestrator-service fallback involved at any point.

**On action-progress feedback:** an engine holds `ui_control` for the
whole pausable/cancellable run and pushes its own live progress panel
directly via `RequestUserInput`/`UpdateUserInputPanel` calls (above) --
including whatever Pause/Cancel buttons it wants shown, on its own
schedule. The bridge has no visibility into (and no interface describing)
the Orchestrator's own internal `execute_action` goal against the engine
-- that's purely between `orchestrator_node` and `engine_node`, never
proxied through this bridge; the panel the user actually sees comes
entirely from the engine's own `RequestUserInput`/`UpdateUserInputPanel`
calls above, not from any action-feedback relay.

#### Where detected objects' pixel-space boxes come from

Each candidate object (§3.1.1's `objects` list) carries `instance_id`,
`perception_class`, and `box` (`[x_min, y_min, x_max, y_max]` pixel
coords, empty when not currently visible).

**Design decision: box comes from whichever `RequestUserInput` goal is
active, not a direct Bridge ↔ Perception subscription.** An earlier
revision of this doc had the bridge subscribe directly to
`rammp_perception_interfaces/ObjectDetections` to get pixel-space boxes.
That's superseded: **detections are not always perception-sourced.** An
object's box can be refined mid-execution by an active engine's own
wrist camera, overwriting whatever the generic Perception feed last
reported for that `instance_id` -- the Orchestrator (not the bridge)
merges both sources into one authoritative, source-agnostic view per
`instance_id`, and supplies whichever is freshest as the `objects` list
of its own browse-session goal (or, while an engine is executing, the
engine supplies its own candidates directly, which may be at a different
resolution/field of view entirely). If the bridge read boxes from
Perception directly, it would only ever see the generic/initial-scene
detection and would miss engine-sourced refinements entirely.

This also removes the need for a mask/`label_image`-based *precise*
hit-test mechanism (floated in an earlier revision): since the freshest
box may come from an engine's own camera rather than the shared scene
Perception feed, there's no single mask image guaranteed to cover every
object consistently. `box`-only hit-testing (UE does a simple
point-in-rectangle check against the latest pushed `box`) is simpler and
is the **sole** tap-to-select overlay mechanism, not a fallback.

`source` (§5.2.D) is what keeps box pixel-coordinates coherent once the
*source* camera changes: a box pushed as part of the Orchestrator's own
browse-session goal is tagged `"scene"` and is in the scene camera's pixel
space (§3.2, the base layer in §5.2.A); a box pushed as part of an
executing engine's own goal is typically tagged `"overlay"` and is in
*that engine's own camera's* pixel space (the overlay layer) -- a
different resolution/field of view in general, though an engine may tag
a given object `"scene"` instead if it's reusing a World-State/scene-
camera box rather than one from its own camera. UE must look at each
object's own `source` to know which video channel to hit-test/draw that
object's `box` against, not always the base layer.

### 3.2 Bridge ↔ Camera

No shared interface package defines this today -- the camera driver
(the fleet's `rammp-suite-software` Gemini/OAK containers, per
`rammp-deployments/december_2026/sheppy-manifest.yaml`'s `scene_camera`
node) lives outside this workspace, not inside it. The bridge subscribes
directly to its raw `sensor_msgs/Image` color/depth topics (`color/
image_raw` + a depth topic, see below -- no `sensor_msgs/CameraInfo`
subscription yet, intrinsics aren't needed for anything implemented so
far) to get the actual pixel data for the "RGBD" source in §5.2.A's
camera stream. Implemented in `ui_bridge_node.py`'s
`_on_scene_camera_color`/`_on_scene_camera_depth` (params
`scene_camera_color_topic`/`scene_camera_depth_topic`); every frame is
landed and forwarded to UE as the §5.2.A base layer.

This is deliberately its own peer, not folded into §3.1 (Orchestrator,
which never touches pixel data) or §3.3 (Engine node, which owns
*engine-specific* cameras like a wrist cam tied to one engine's
activation lifecycle): the scene camera exists independent of any
engine or task, and Perception (see §3.1's "Where detected objects'
pixel-space boxes come from" note) is itself only a *consumer* of this
same feed
(`Detect.srv`/`StartTracking.srv` take an `image_topic` parameter rather
than publishing one) -- so the bridge reading the camera directly is
peer to Perception reading it, not a dependency on Perception.

**Topic names (resolved):** `/scene_camera/color/image_raw` for color,
always. Depth's topic name is **not** uniform across the `scene_camera`
alternatives a robot profile can select (per the sheppy manifest): the
Orbbec Gemini 336L (`gemini336l_docker`) publishes
`/scene_camera/depth/image_raw` (registered to the color frame), while
the OAK-D Pro W (`oak_d_pro_w_docker`, the current `flatbot` profile's
selection) publishes `/scene_camera/depth/image_rect_raw` instead -- the
bridge's `scene_camera_depth_topic` param defaults to the latter and
must be overridden per-robot if a different alternative is selected. The
`scene_camera_mock` alternative (used for dev/testing) only publishes
color, no depth, so depth-dependent code paths can't be exercised
against it yet.

### 3.3 Bridge ↔ Engine node

No shared interface package defines this today. This peer has two
distinct parts, one in each direction:

#### 3.3.1 Camera subscription (bridge is client)

**Implemented.** It's a **single shared topic, not per-engine**, unlike
an earlier revision of this section proposed. The reference engine
wiring (`rammp_orchestrator.ros.engine_node.EngineNode`) only advertises
`~/activate`/`~/hibernate`/`~/control`/`~/execute_action` -- all
Orchestrator-facing, not a camera topic a UI would subscribe to -- so no
engine-identity information is available to the bridge via that path
either way.

While an engine is active and working a task, it may have its own camera
(e.g. a wrist cam) that's more useful to the user than the scene camera
for that moment -- and unlike §3.2's scene feed, this engine stream is
expected to already have any interaction mask/overlay the engine wants to
show **rendered directly into the RGB pixels** by the engine itself
(burned-in, not a separate mask/segmentation channel), since this is a
task-in-progress highlight for the user to watch, not a tap-to-select
surface on its own (see §3.3.2 for how tap-to-select works against it).
**It never replaces the scene camera** -- §3.2's feed keeps
subscribing/streaming continuously regardless, and this engine stream is
additive on top of it (UE composites the two, per §5.2.A) only for as
long as some engine is actually sending frames.

**Design decision: one fixed topic name (`engine_overlay_topic`, default
`/engine_overlay/image_raw`), the bridge is its only subscriber, and
every engine that has an overlay camera publishes
`rammp_ui_bridge_interfaces/EngineOverlayImage` to that same name** --
not a per-engine topic-name parameter/config table. This is safe in the
common case because the Orchestrator's resource-locking already
guarantees **only one engine can hold execution resources (and so be
doing anything worth showing an overlay for) at a time** -- see
`core/orchestrator.py`'s resource acquisition on activate/execute -- but
a crashed or slow-to-release engine could still leave a stale publisher
open, so the bridge doesn't just trust "whatever arrives." Instead:

**Token-gated arbitration.** The bridge is the arbitration *server* for
this resource (the "UI control" resource -- it also gates §3.3.2's
`RequestUserInput`, since both represent the one currently-active
engine's exclusive right to talk to the UI), reusing the same
AcquireControl/ReleaseControl/ControlStatus protocol that
`rammp_arm_interfaces`/`rammp_base_interfaces` already use for hardware
arbitration (see `rammp_common_interfaces`). The bridge hosts three
endpoints:

- `~/ui_control/acquire_control` (`rammp_common_interfaces/AcquireControl`) --
  called with an `owner_id` identifying the caller, whenever it's about to
  start publishing overlay frames and/or calling `~/request_user_input`.
  Like the hardware-arbitration precedent, this call **seizes**: it always
  succeeds and always returns a fresh 16-byte token (or the caller's own
  pre-generated one, see below), even if another owner currently holds
  it -- the "seize" semantics mean a stuck/crashed owner can never
  permanently block a correctly-behaving new owner. In practice there are
  two distinct callers:
  - **An engine** (by operational contract, via the Orchestrator's own
    `~/acquire_ui_control` proxy, not this endpoint directly -- see
    `rammp-orchestrator/docs/ENGINE_UI_INTEGRATION_GUIDE.md` §2.1),
    around the start of a pausable/cancellable `execute_action` run or
    any other time it needs to show its own panel/overlay -- not
    necessarily tied to `activate()`. It holds the token for as long as
    it owns the live UI (e.g. the whole progress panel, including
    Pause/Cancel, for one `execute_action` goal) and releases/lets its
    own goal end when done. While an execution is in progress, the
    Orchestrator's acquire-proxy endpoints (`~/acquire_ui_control`,
    `~/acquire_arm_control`, `~/acquire_base_control`) all inject that
    one execution's own session token (`AcquireControl.Request.token`
    non-all-zero) instead of asking each resource to mint its own -- the
    bridge grants exactly that token when it sees one supplied, so an
    engine's `ui_control` token and its arm/base-control token (echoed
    back in messages like `rammp_arm_interfaces/TwistSetpoint.token`)
    end up identical for that execution, letting the engine stamp one
    token everywhere instead of tracking several.
  - **The Orchestrator itself**, with `owner_id="rammp_orchestrator"`,
    once an `execute_action` goal finishes (regardless of outcome) --
    this is both the explicit "hand control back" step and a safety net
    if the engine crashed without releasing. Granting this reclaim is
    what triggers the bridge to refresh the panel: `_on_ui_acquire_control`
    recognizes this `owner_id` and re-runs `select_object` for whatever's
    currently selected (not the activations cached from the original
    tap, which would otherwise show pre-action availability, e.g. a
    fridge still offering "open" after it was just opened), then pushes
    the refreshed `InteractionPanel`. If nothing is selected, or the
    object is no longer selectable, it falls back to the idle panel.
- `~/ui_control/release_control` (`rammp_common_interfaces/ReleaseControl`) --
  called by the current owner (with its token) when it's done, e.g. from
  its own `hibernate`. Refused (token mismatch) if called by anyone else.
- `~/ui_control/status` (`rammp_common_interfaces/ControlStatus`, published
  latched/transient-local) -- current `owner_id`/`generation`/`owned`/
  `rejected_count`; see §3.1.1 above for the full per-field table and the
  `generation` restart-detection convention.

Every `EngineOverlayImage` frame an engine publishes carries the token it
was granted (`EngineOverlayImage.token`). `_on_engine_overlay_frame`
compares the incoming token against the one most recently granted
(`self._ui_token`) and **silently drops** (incrementing `rejected_count`,
with a throttled warning log) any frame whose token doesn't match --
including frames from a stale/already-released owner. Only frames with a
matching token are forwarded (`_forward_engine_overlay_color`) to UE,
unconditionally, on fixed channel 2, `group="overlay"`,
`stream_id` from `URammsCameraStreamSettings::OverlayColorStreamID`
(default `"engine/overlay"`) -- exactly the same shape as the base
layer's forwarding, just one channel number up. An engine's expected
lifecycle is: call `acquire_control` once it starts needing the UI,
publish `EngineOverlayImage` frames (and/or call `~/request_user_input`,
§3.3.2) stamped with that token while active, and call `release_control`
(or just let its holding goal end) when done -- at which point the
Orchestrator reclaims control per the bullet above. Every grant/mint is
logged (`ui control acquired by '<owner_id>' (minted a new/using
orchestrator-supplied token ..., generation N)`) so it's visible in the
node's log which owner holds the UI and when it changed hands. UE's own
receive-timeout still handles falling back to the base-layer-only view if
nothing is forwarded for a while (see §5.2.A).

- `~/engine_overlay/set_visible`
  (`rammp_ui_bridge_interfaces/SetEngineOverlayVisible`) -- lets the
  current `ui_control` holder show/hide the overlay **in UE**, without
  releasing control or affecting the frame stream itself: frames keep
  flowing to UE exactly as described above regardless of `visible`. The
  handler just validates the token (refused with `accepted=false` on a
  mismatch, same check as everything else in this section) and calls
  UE's Remote Control `"Open Camera Feed"` (`visible=true`) or
  `"Close Camera Feed"` (`visible=false`) UFUNCTION, no parameters --
  show/hide of the overlay widget/material is entirely UE-side logic, the
  bridge is just the token-gated trigger for it. The Orchestrator calls
  this itself with `visible=false` right after every `execute_action`
  finishes (success, failure, or cancel alike), using the fresh token it
  reclaims at that point -- see `rammp-orchestrator`'s
  `docs/RUNTIME_FLOWS.md` §5 -- so an engine doesn't need to hide its own
  overlay before releasing `ui_control`; call this directly only to
  show/hide it at some other specific moment mid-run.

**Not yet decided:** whether this resource also needs a `RevokeControl`
(operator-override, no-token) path for a hard crash-recovery case -- not
implemented yet, deferred until a concrete need shows up.

**Still open:** no real engine in this workspace calls
`acquire_control`/publishes to this topic yet, so this path has only been
exercised with synthetic test traffic (acquire → publish-with-good-token →
publish-with-wrong-token → release → publish-with-stale-token), not a
real wrist camera + engine. The exact image shape/encoding a real
manipulation engine's wrist camera would publish is still unconfirmed.

#### 3.3.2 User-input request (bridge is server) -- see §3.1.1

**Superseded by §3.1.1.** This subsection used to describe a separate,
engine-specific `RequestUserInput`/`UpdateUserInputPanel` mechanism,
contrasted with a (then still-existing) Orchestrator-specific
`select_object`/`deselect`/`control`/`execute_action` surface. That split
no longer exists: §3.1.1 now describes the single, caller-agnostic
protocol used identically whether the current caller is the Orchestrator
(its own always-open browse session) or an engine (while it holds
`ui_control` for an `execute_action` run). Nothing engine-specific
remains to document here beyond what §3.1.1 already covers; this heading
is kept only so existing cross-references (§5.1, §5.2.A/C/D) resolve to
the right place.

### 3.4 Bridge ↔ Hardware node -- **arm + base joint states implemented as a Gen1-compatible array**

No shared interface package defines this (it's plain `sensor_msgs/msg/
JointState`, no bridge-specific message type needed). Unlike §3.3's engine
camera (which only exists/matters while a specific engine is active),
this telemetry -- arm joint states, chair/base speed and status -- is
**always-on and independent of engine selection**, analogous to how
§3.2's scene camera is independent of Perception. It comes from whatever
node(s) directly own that hardware (e.g. an arm driver publishing
`/joint_states`, a base/chair driver publishing speed/odometry/fault
status) rather than being proxied through any engine or through the
Orchestrator's generic World-State JSON snapshot (`get_world_state`'s
`snapshot_json`, not meant for high-frequency structured telemetry).

**Implemented: arm + base joint states, as Gen1's own hardcoded array.**
The bridge subscribes directly to `arm_joint_states_topic` (default
`/joint_states`, `sensor_msgs/msg/JointState`) -- see
`rammp-deployments`' `december_2026/sheppy-manifest.yaml`'s `arm` node,
whose real alternative (`kinova_gen3_driver`/`kinova_gen3_driver_nightly`)
publishes the Kinova Gen3's 7 arm joints plus the 2F-85 gripper's own
joint on this topic, and whose mock alternative (`arm_mock`) publishes
the same topic name with empty `name`/`position` arrays, purely to keep
it wired up on a workstation profile with no arm attached -- and to
`base_joint_states_topic` (default `/base/joint_states`) for the
chair/base's own joints, when a base driver publishes them. **Reverted
design decision: forward a Gen1-compatible 53-element float array, not
by joint name.** This bridge previously forwarded every joint in the
message by name (`UpdateArmJointStates`, `{"Names": [...],
"PositionsDeg": [...]}`), expecting UE's own blueprint to resolve each
name to its skeleton bone -- that never actually animated anything in
UE. `_build_set_joints_array`/`_forward_set_joints` instead replicate the
Gen1 prototype's confirmed-working `set_ui_joints`
(`rammp_prototype_gui/Gui_bridge.py`) byte-for-byte: a fixed 53-element
float array keyed to specific skeleton-bone indices (radians converted
to degrees, a few arm axes sign-flipped to match the skeleton's
mirrored convention, the gripper's one open/close joint mapped to each
finger's own ±45° bone, and the chair's two carriage joints converted to
centimeters instead of degrees), sent via a Remote Control call, `SetAllJointTargets`
(`{"Values": [...]}`) -- confirmed live against a running UE instance's
`RCPS` preset (`UnderlyingFunction.Name == "SetAllJointTargets"`, owned
by its `RammsSkeletalPose` component; DisplayName "Set All Joint
Targets"), not a guess like the earlier "SetJoints"/"setJoints"
placeholder this replaced (see `RESOLVED_FUNCTION_CPP_NAMES`). Whichever JointState (arm or
base) arrives first/most-recently is cached and combined with the other
cached one on every forward, so either updating alone still sends a
complete, correctly-combined array; an absent or too-short JointState for
either half simply leaves that half of the array at 0.0, same as Gen1
leaving `self.arm_joints`/`self.base_joints` unpopulated. An empty
`JointState` (the mock) is handled the same way. This hardcodes one
chair+arm robot's skeleton-bone layout (the same limitation Gen1 had),
but it is the layout this specific UE asset actually understands.

This is the source for §5.2.B's "system status" channel (the joints
portion of it).

**Verified:** `test/test_set_joints_array.py` (5 tests) confirms the
array-building math -- index offsets, radian→degree conversion, the five
sign-flipped arm axes, the gripper's open/closed threshold, the
chair/base's carriage-to-centimeters conversion, and all-zero/partial
behavior when a JointState is absent or too short -- exactly matches
Gen1's `set_ui_joints`. Also manually confirmed directly against a live
UE instance (`GET /remote/preset/RCPS`, then a direct
`PUT /remote/object/call` on `SetAllJointTargets` with a real 53-value
array): the function exists, its parameter key is `Values` (a flat
array), and the values round-trip correctly as doubles -- its own
UFUNCTION description warns of a `TArray<float>` deserialization bug
(values doubled with a zero prepended), but since this bridge already
sends plain Python floats as JSON numbers (parsed by UE as the
`TArray<double>` this UFUNCTION actually declares), that bug doesn't
apply here. End-to-end verification that the skeleton actually animates
in the running level (not just that the Remote Control call succeeds)
is still pending a live run with `ui_bridge_node` itself.

**Still TBD** (tracked in §7): chair/base speed/odometry/fault-status
*telemetry* (distinct from the joint *positions* now forwarded above) --
a mock base driver exists now (`rammp_orchestrator/ros/
mock_base_driver_node.py`), but it only consumes `rammp_base_interfaces/
TwistSetpoint` for resource-arbitration purposes (per the engine's `base`
lock); it doesn't publish any speed/odometry/status telemetry topic, so
there's still nothing for the bridge to subscribe to for that part of
§5.2.B.


## 4. UI-facing interface (ROS2 server/publisher side)

| Interface | Type | Direction | Meaning |
|---|---|---|---|
| `~/ue_connection` | `std_msgs/Bool` | published | Whether the UE WebSocket is currently connected, at `connection_publish_period` |
| `~/request_user_input` | `RequestUserInput.action` (§3.1.1) | server | Called by whichever caller currently holds `ui_control` -- the Orchestrator's own browse session, or an active engine -- whenever it needs the user to tap a button or a candidate object |
| `~/request_user_input/update` | `UpdateUserInputPanel.srv` (§3.1.1) | server | Called by the same current `ui_control` holder to change what's displayed without ending the open goal |
| `~/ui_control/acquire_control` | `rammp_common_interfaces/AcquireControl` (§3.1.1) | server | Seizes the `ui_control` grant for a new `owner_id` |
| `~/ui_control/release_control` | `rammp_common_interfaces/ReleaseControl` (§3.1.1) | server | Releases the grant, if called by its current holder |
| `~/ui_control/status` | `rammp_common_interfaces/ControlStatus` (§3.1.1) | published (latched) | Current `ui_control` owner/generation/rejection-count |
| `~/engine_overlay/set_visible` | `rammp_ui_bridge_interfaces/SetEngineOverlayVisible` (§3.3.1) | server | Called by the current `ui_control` holder to show/hide the overlay in UE (triggers UE's `Open`/`Close Camera Feed` RC function) without releasing control |

No other services, actions, or topics advertised to ROS2 clients besides
those listed above; all UI interaction besides them happens over the UE
WebSocket, not ROS2. The bridge's one Orchestrator client is
`/rammp_orchestrator/execute_action`, for the Home and gripper buttons
(§5.1); it also subscribes to `/gripper_state` for them.

## 5. UE-facing interface (Remote Control WebSocket)

Transport: UE's Remote Control WebSocket API
(`ws://<ue_host>:<ue_ws_port>`), with the bridge registering `ue_preset` on
every connect (including reconnects after a dropped connection).

**Calls into UE are WS `object.call` messages, which UE doesn't reply to.**
UE writes at most one queued WebSocket message per client per frame (24/s on
the Jetson) and its queue has no limit, so every reply competes for that budget
and anything beyond it waits, delaying every later reply and event. The bridge
therefore sends its inputs (`UpdateDetectedObjects`, `SetAllJointTargets`,
`UpdatePanel`, `Open`/`CloseCameraFeed`) as

```json
{"MessageName": "object.call", "Parameters": {"ObjectPath": "/Game/Maps/Map_UI.Map_UI:PersistentLevel.RammsBridgeReceiver_1", "FunctionName": "UpdatePanel", "Parameters": {"PanelJSON": "..."}, "GenerateTransaction": false}}
```

addressed by the `UFUNCTION`'s own name on the object(s) the preset exposes it
on (`OwnerObjects`), both found by `resolve_functions()` on every connect --
and forgotten on every new connection, since a restarted UE can have recreated
its objects at other paths and a call to a stale one fails silently. UE
sends nothing back, success or failure; a failed call is only logged on UE's
side as `WebSocket Function call failed`. Until resolution has found a
function, a call falls back to the tunnelled preset call below, which UE does
reply to. So that those replies can't crowd out the discovery replies that would
end the fallback, **only one fallback call per function is unanswered at a
time, and only the newest call waits behind it** (each input carries the whole
current state, so an intermediate one is not worth sending). Unpaced, the
inputs' 40/s plus the joints' 10/s outran UE's 24 replies/s: after a few seconds
unresolved, every discovery reply arrived later than its timeout, nothing
resolved again on that connection, and no UI event arrived (measured against
RammpUI). Once a function resolves, its newest call goes out as `object.call`
and any older fallback still waiting is dropped. A call never lands after a
newer one for the same function: the first call on a connection can wait for
discovery while later ones go out as fallbacks, and it is dropped when it
resumes if a newer one came meanwhile (sent then, it would have left UE on the
older panel or camera-feed state).

**Requests that need an answer** (preset discovery, the UI-event baseline) go
through the WS `"http"` tunnel with a `RequestId`, which UE echoes at the top
level of its reply, so each reply is matched to its request. Discovery
describes every preset in one `PUT /remote/batch` request, so it costs two
replies per connection whatever the number of presets. (UE's WS `"batch"`
message doesn't help: it replies to each request in it separately.)

**Through the tunnel, preset functions are addressed by their exposed label,
not their C++ name.** The receiver's `PollUIEvents` is exposed as
`Poll UIEvents`, `UpdatePanel` as `Update Panel`, and so on, so the call is
`PUT /remote/preset/RCPS/function/Poll%20UIEvents`;
`.../function/PollUIEvents` fails with
`"Unable to resolve the preset field."`

**Parameter names are matched against the `UFUNCTION`'s own signature, and
unrecognised ones are dropped silently.** An unknown parameter returns HTTP 200
and the function receives an empty string -- in `UpdatePanel`'s case, clearing
the panel rather than updating it. There is no error to catch, so the argument
names are worth getting right: `UpdatePanel(PanelJSON)`,
`UpdateDetectedObjects(DetectedObjectsJSON)`,
`UpdateWorldState(WorldStateJSON)`, `PollUIEvents(SinceSequence)`.

Matching is case-**in**sensitive, so `PanelJSON`, `PanelJson` and `paneljson`
all land -- only a genuinely unrecognised name is dropped. (Verified against a
live editor by sending a distinct payload under each spelling and reading back
what the receiver logged.)

### 5.1 UE → bridge: UI event schema

**UE buffers every tap behind a monotonic sequence counter, and the bridge
takes the events from it in one of two ways** (`ue_ui_events_mode`), plus a
legacy one. All funnel into the same handler (`_on_ue_user_input`), one
event's JSON at a time.

1. **Notifications of `UIEventsJson` (`notify`, the default).** The bridge is
   registered for the preset's notifications, and UE sends a
   `PresetFieldsChanged` message whenever the receiver's `UIEventsJson`
   (below) changes, carrying its new value: UE's last 16 events. Several
   changes within one notification interval arrive as one message, but its
   value still holds every event, so the bridge dispatches each event whose
   `seq` is above the last one it handled, in `seq` order, exactly once.
   Nothing polls. On each connection the bridge first reads the property's
   current `latest_seq` and starts there, so the events UE still holds from
   before the connection (a previous bridge run's taps) aren't replayed.
   Notifications that arrive before that read's reply are held, then looked
   at again: UE sends them in order with its replies, so none holds anything
   newer than the starting point, and one with a lower `latest_seq` is just
   older -- not UE's sequence restarting, which would replay every event it
   holds. Discovery (and with it this read) runs once per connection even
   when several callers ask for it at once.
   UE detects the change in packaged builds by watching the property every
   `RemoteControl.FramesBetweenPropertyWatch` frames, and in the editor and
   `-game` from `RammsBridgeReceiver`'s own change notification; it sends
   notifications every `WebControl.FramesBetweenPropertyNotifications`
   frames (RammpUI's `DefaultEngine.ini`: 2 and 1). Measured against RammpUI
   at 24 FPS with 40 inputs/s going the other way: about 75 ms from UE
   posting an event to the bridge's handler.
2. **`PollUIEvents` (`poll`).** The bridge calls the preset function
   `PollUIEvents(SinceSequence) -> (LatestSequence, Events)` at
   `ue_ui_event_poll_rate_hz` (default 15 Hz). `Events` is an array of JSON
   **strings**, one per event, each with its own `seq`. Each poll is a
   request and a reply, so it uses UE's per-frame message budget even when
   nothing happened.
3. **Property push (legacy).** The bridge also watches the preset property
   named by `ue_user_input_property_label` for `ChangedFields` events, for
   UI builds that predate the receiver.

The shipped receiver's own outbound property is **`UIEventsJson`** (exposed
on the preset with the label `UIEvents Json`), and it holds an *envelope*
rather than a single event:

```json
{"latest_seq": 7, "events": [{"event_type": "button_press", "button_id": "deselect", "seq": 7}]}
```

So a client reading that property must take `events[]`, not parse the value
as one command object.

**Event shapes, as `URammsBridgeSubsystem` emits them:**

```json
{"event_type": "button_press",  "button_id": "deselect", "seq": 7}
{"event_type": "object_tapped", "instance_id": "cup_1", "stream_id": "camera/scene/color", "seq": 8}
{"event_type": "object_tapped", "instance_id": "cup_1", "stream_id": "camera/scene/color",
 "tap_point": [412.5, 233.25], "image_size": [1280, 720], "seq": 9}
{"event_type": "object_tapped", "instance_id": "", "stream_id": "engine/overlay",
 "tap_point": [232.6, 300.1], "image_size": [640, 360], "seq": 10}
```

- `seq` is present on every event and increases monotonically.
- `stream_id` is included on `object_tapped` when the UI knows where the
  object was tapped, and omitted when empty.
  - A tap on a camera image sends the camera's stream id, the same id space
    as §5.2.A's `stream_id`s (`camera/scene/color`, `engine/overlay`).
  - A tap in the 3D view sends the detection's `source` instead (`scene`,
    `overlay`).
- `tap_point` and `image_size` come with an `object_tapped` on a camera
  image (rammp-org/ramms-ui#64), and are absent for a tap in the 3D view:
  - `tap_point` is `[x, y]` where the tap landed, in pixels of that
    camera's frame. The origin is the top-left corner, x right, y down:
    the same space as the `box`/`centroid` this bridge sends UE.
  - `image_size` is `[width, height]` of that frame.
  - Both are forwarded to the active goal's `feedback_json`
    (USER_INPUT_JSON_SCHEMA.md §5), together or not at all.
- An empty `instance_id` with a `tap_point` is a tap on the camera
  overlay's image away from its markers. An empty `instance_id` without
  one is a tap off everything (UE's "tap off to deselect").
- `object_tapped` is the name UE actually sends. Earlier revisions of this
  document called it `select_object`; the bridge still accepts that spelling
  from the legacy property path, and treats the two as identical.
- `cmd` is accepted in place of `event_type` for compatibility with earlier
  mocks/tooling built against this document's original naming.

**Governing principle: UE only ever reports a tap -- it never sends a
domain command directly.** UE has exactly two things a user can tap: an
object (in the camera view or a world-state list) or a button (on the
current `InteractionPanel`, §5.2.C). UE just echoes back whichever opaque
ID (`instance_id` or `button_id`) the bridge most recently assigned it;
the bridge is the only side that knows what that ID actually means and
resolves it internally.

**Dispatch: resolved purely against whichever `RequestUserInput` goal is
currently active (§3.1.1) -- there is no other dispatch path.** On a
`object_tapped`/`button_press` command, the bridge checks whether a
`RequestUserInput` goal is currently open *and* the tapped ID matches
something that goal is offering (one of its `objects`' `instance_id`s, or
one of its `panel_json`'s `button_id`s). A matching `object_tapped` is
consumed as feedback (the goal stays open, §3.1.1 point 3); a matching
`button_press` completes the goal. An `object_tapped` with an empty
`instance_id` and a `tap_point` (a tap on a camera image away from every
object) goes to the open goal as `image_tapped` feedback; one with an
empty `instance_id` and no `tap_point` (a tap off everything else) goes to
it as `non_object_tapped` feedback (rammp-org/rammp-UI-bridge#28) --
either way, whatever that goal offers. If no goal is open, or the tapped
ID doesn't match what it's offering, the bridge logs a warning and drops
the command -- nobody is currently offering that tap, since exactly one
caller (the Orchestrator or one executing engine) ever holds `ui_control`
at a time (§3.1.1).

**The Home and gripper buttons** (`{"event_type": "arm_control", "action":
"home_arm" | "toggle_gripper", "seq": N}`, rammp-org/rammp-ui#133) are the one
exception: they are about no panel, so they neither need nor end a
`RequestUserInput` goal. Each tap sends the Orchestrator one `execute_action`
goal for the `go_home` engine:

| `action` | `go_home` action |
|---|---|
| `home_arm` | `home` |
| `toggle_gripper` | `close_gripper` with the gripper open (`/gripper_state` position at most 0.10), else `open_gripper` |

The Orchestrator refuses it while another action runs. The bridge itself
ignores a tap, and logs why, when the Orchestrator is not up, when the
gripper's state is missing or over 1 s old (`toggle_gripper` only), and in
`ue_ui_events_mode:=poll`, which can replay taps from before the bridge
started. It needs the `go_home` engine and an Orchestrator with
`objectless_actions`.

Unknown `event_type`/`cmd` values, and values that don't parse as JSON at
all, are logged and dropped the same way -- never forwarded to anyone --
so a UI/Blueprint bug is visible during development without crashing the
node.

### 5.2 bridge → UE: four channels

Bridge → UE traffic is organized into four channels with different
transports and update rates, rather than one undifferentiated stream of
Remote Control function calls:

#### A. Camera stream (video data plane)

Uses the RMSS binary TCP streaming protocol from the
[`ramms-tools`](https://github.com/rammp-org/ramms-tools) dependency
(MIT licensed; install with
`pip install git+https://github.com/rammp-org/ramms-tools.git@v0.5.0` -- see
README.md's "Prerequisites"), imported as `ramms_tools.streaming` rather
than vendored -- the bridge only uses `StreamSender`, since it never
receives -- `StreamSender.send_image`/`send_depth_uint16` framing, not
the Remote Control WebSocket, since this is bulk pixel data. Two layers,
not two interchangeable sources:

- **Base layer -- RGBD from the scene camera (§3.2), always streaming.**
  Color + depth, continuously, regardless of whether any engine is
  active. Detected-object information for a given frame is pushed
  separately (§5.2.D), not in-band. **Implemented**:
  `_forward_scene_camera_color`/`_forward_scene_camera_depth` push every
  frame landed by §3.2's subscriptions straight through to UE, on fixed
  channels 0 (color)/1 (depth), `group="camera/scene"`,
  `stream_id="camera/scene/color"`/`"camera/scene/depth"`. Depth is sent
  via `send_depth_uint16` for `16UC1`/
  `mono16` encodings (native camera mm depth, no conversion); any other
  depth encoding (e.g. `32FC1`) falls back to generic `send_image` with
  `fmt` set to the ROS encoding string, pending a real depth source to
  confirm which encodings actually show up. Depth frames additionally
  carry `metadata.intrinsics` (`fx`/`fy`/`cx`/`cy`, from the depth topic's
  own `CameraInfo`, *not* the color one) and `metadata.transform`
  (`{"x","y","z","roll","pitch","yaw"}`, cm/deg, `transform_space:
  "relative"`) -- the scene camera's pose relative to `tf_base_frame`, so
  UE can reproject depth pixels into world space without any hardcoded
  camera-mount assumption (§7, issue #8). The pose is looked up by TF
  against `scene_camera_depth_frame_id` (a hardcoded param, not the live
  depth `Image`'s `header.frame_id` -- this node doesn't need to
  subscribe to depth at all when python-side streaming is disabled, the
  common deployment, where the C++ `rammp_ui_bridge_streaming` node
  handles pixels instead), normally a ROS *optical*-convention frame,
  e.g. the default `scene_camera_color_optical_frame`: +Z forward, +X
  right, +Y down, REP 103), **not** a separately-named body frame --
  that's the only frame guaranteed to match the intrinsics/pixels
  actually being sent, including any body<->optical translation offset.
  Its rotation is then corrected back to UE's own +X-forward camera
  convention by a single fixed rotation (`_tf_to_ue_extrinsics(...,
  optical=True)`,
  `_OPTICAL_TO_BODY_QUAT` in `ui_bridge_node.py`) before the existing
  ROS->UE Y-axis flip. `scene_camera_tf_frame` is kept only as a manual
  override for a frame that's already in UE's body convention (left ""
  by default, meaning "use `scene_camera_depth_frame_id`").
- **Overlay layer -- RGB from an active Engine node's own camera (§3.3),
  optional and additional.** An engine only opens this second stream
  when it has something detailed to show the user (e.g. a wrist-camera
  close-up during a manipulation step); the base layer keeps streaming
  the whole time. UE composites the overlay on top of the base layer
  (with the base layer blurred/dimmed behind it) whenever frames are
  arriving on the overlay stream -- it's a highlight on top, not a channel
  switch. **It does not time out.** The overlay keeps showing its last frame
  until the feed is closed explicitly, which the Orchestrator or the executing
  engine does when that engine stops, so the scene camera and the rest of the
  UI come back; a stream merely going quiet is not that signal. (Confirmed
  against a running editor: seconds after an overlay stream stopped, its last
  frame still filled the view.) An earlier revision of this section said UE
  fell back to the base layer "the moment the engine stops sending (stream
  ends/times out)", which would make the hand-back implicit and racy.

  Any interaction mask/overlay the engine wants to show is already
  **rendered into this stream's RGB pixels by the engine itself** (not a
  separate mask
  channel); detections during this time still arrive via §3.1/§5.2.D,
  exactly as with the base layer -- neither layer itself carries
  detected-object semantics. **Implemented**: `_on_engine_overlay_color`/
  `_forward_engine_overlay_color` subscribe to the single shared
  `engine_overlay_topic` (§3.3.1) and push every frame through to UE on
  channel 2, `group="overlay"`, `stream_id="engine/overlay"` -- but no
  real engine publishes to it yet, so this has only been exercised with
  synthetic test traffic, not a real wrist camera.

- **Fisheye layer -- the chair's fisheye cameras, always streaming
  (`camera_stream_node` only).** RammsUI projects these around the chair
  (its ellipsoid and plane projections), each through its own lens and pose;
  they are not shown as a camera view. **Implemented** in
  `rammp_ui_bridge_streaming`'s `camera_stream_node` (the C++ forwarder the
  robot runs, below), not in `ui_bridge_node`'s Python forwarding.
  - **Which cameras:** `fisheye_cameras` (string array, default the six GMSL
    fisheyes `fisheye_front_left`, `fisheye_front_right`,
    `fisheye_side_left`, `fisheye_side_right`, `fisheye_rear_left`,
    `fisheye_rear_right`); each name's topics are `fisheye_image_topic`
    (default `/{name}/image_raw/compressed`) and `fisheye_camera_info_topic`
    (default `/{name}/camera_info`) with `{name}` replaced. An image topic
    ending in `compressed` is a `sensor_msgs/CompressedImage` (JPEG or PNG),
    any other a raw `sensor_msgs/Image` (`bgr8`, `rgb8`, `bgra8`, `rgba8`,
    `mono8`). `forward_fisheye_cameras:=false` subscribes to none of them.
  - **Channels and ids:** channel `fisheye_channel_base` (default 10; 0-2,
    the scene camera's and overlay's, is refused and no fisheye is forwarded)
    + the camera's index in the list; `stream_id` `camera/<name>/color`, `group`
    `camera/<name>`, `role` `color`, `name` e.g. "Fisheye front left" -- the
    ids `ramms-bag play` gives the same cameras.
  - **Pixels:** with `fisheye_send_compressed` (default true) a
    `CompressedImage` frame is sent as it is -- its JPEG (or PNG) bytes, about
    110 KB a 1280x800 frame, as `IMAGE_DATA` with the RMSS compression flag
    (`FLAG_COMPRESSED`, codec JPEG/PNG) and `fmt` `"jpeg"`/`"png"`, `w`/`h`
    read from the image's own header (no decode) -- and RammsStreaming's sink
    decodes it, off UE's game thread, into the same BGRA8 texture a raw frame
    makes. That needs ramms-streaming's JPEG/PNG sink support
    (rammp-org/ramms-streaming#13); an older sink drops such frames as an
    unknown format. With it false, or for a raw `Image` topic, the frame is
    decoded here (OpenCV) and sent as `bgra8` (about 4 MB a frame), resized by
    `fisheye_scale` (default 1.0: as published, 1280x800), which applies only
    to frames decoded here. Each camera has a thread of its own, so the
    executor that serves the scene camera and the overlay only ever stores a
    message pointer; a frame that arrives before the previous one was taken
    replaces it.
    `fisheye_max_fps` (default 10; the cameras publish 30; <= 0 sends every
    frame) is applied before decoding. Every stream shares the one RMSS
    connection, so the sender's queue keeps the frames waiting per channel
    (`FairFrameQueue`: the newest frame of a channel replaces its older one,
    and channels take turns) -- a burst of fisheye frames cannot evict the
    scene camera's, as `ramms_tools`' single four-frame queue would.
  - **`metadata.intrinsics`:** the `CameraInfo`'s K, scaled to the frame
    actually sent (`fx * s`, `(cx + 0.5) * s - 0.5`), plus `distortion_model`
    and `d` as the `CameraInfo` has them (`equidistant` and four
    Kannala-Brandt coefficients for these cameras) -- RammsUI's
    `RammsStreamCameraBridge` reads them and projects an equidistant camera
    through `r = f * theta_d` rather than a pinhole's `r = f * tan(theta)`.
    The two keys are sent for a fisheye model, or for any model with a
    nonzero `d`, and never for a pinhole, so the scene camera's metadata is
    unchanged. A frame is held back until its camera's `CameraInfo` has
    arrived (a fisheye image sent with a pinhole's assumption would land
    wrong everywhere but its middle), or when the `CameraInfo`'s aspect ratio
    is not the frame's.
  - **`metadata.transform`:** the pose, in `tf_base_frame`, of the frame the
    image is stamped in (its `header.frame_id`, `<name>_optical_frame` for
    these drivers; that name when the image has none) -- an optical frame
    (REP 103), so its rotation is turned to the camera's body frame with the
    same fixed `_OPTICAL_TO_BODY_QUAT` correction as above before the ROS->UE
    flip. The cameras' mounts (`base_link -> fisheye_*`, solved by
    `rammp-suite-software`'s fisheye calibration) come from the robot's
    `transforms/cameras.yaml` through `static_tf`; the drivers publish
    `<name> -> <name>_optical_frame`. TF is not waited for: a camera with no
    pose yet goes out without `transform` (RammsUI does not project it) and
    says so once in the log; once found, the last pose is kept.

- **Wrist camera layer -- RGBD from the wrist camera, always streaming
  (`camera_stream_node` only).** The OAK on the arm's sensor puck, forwarded
  exactly as the base layer is but with ids and channels of its own, so
  RammsUI shows it in 3D alongside the scene camera (its projection manager
  makes a projector for every colour stream and links the depth stream of the
  same `group` to it). This is not the overlay layer: an engine that shows the
  wrist camera as its own close-up still does that through §3.3's arbitrated
  `engine_overlay_topic`. **Implemented** in `camera_stream_node` (not in
  `ui_bridge_node`'s Python forwarding).
  - **Which topics:** `wrist_camera_color_topic` (default
    `/wrist_camera/color/image_raw`), `wrist_camera_depth_topic`
    (`/wrist_camera/depth/image_rect_raw`, registered to the colour), and
    their `CameraInfo`s, `wrist_camera_color_camera_info_topic` /
    `wrist_camera_depth_camera_info_topic` (`/wrist_camera/color/camera_info`,
    `/wrist_camera/depth/camera_info`). `forward_wrist_camera:=false`
    (default true) subscribes to none of them.
  - **Channels and ids:** `wrist_camera_color_channel` /
    `wrist_camera_depth_channel` (default 3 / 4; refused, and the wrist
    camera not forwarded, if they are the same, outside 0-65535 or among the
    scene camera's and the overlay's 0-2; the fisheyes are not forwarded if
    their run of channels takes either); `stream_id`
    `camera/wrist/color` / `camera/wrist/depth`, `group` `camera/wrist`,
    `role` `color` / `depth`, `name` "Wrist camera" / "Wrist camera depth".
  - **Pixels and intrinsics:** as the base layer's: colour as it is
    published (`send_image`), depth as `send_depth_uint16` for `16UC1`/`mono16`,
    each with its own `CameraInfo`'s `fx`/`fy`/`cx`/`cy`.
  - **`metadata.transform`:** the pose, in `tf_base_frame`, of the frame each
    image is stamped in (its `header.frame_id`, the colour optical frame for
    the OAK driver), turned from optical to body as the fisheyes' is -- or of
    `wrist_camera_tf_frame` instead when that names a body frame (default
    empty). Unlike the scene camera's, it is looked up at the frame's own
    stamp, since the camera moves with the arm (`base_link -> arm_mount ->`
    the arm's joints `-> arm_end_effector_link -> wrist_camera`); when TF has
    not caught up with the frame it is the latest pose, and a frame is never
    held back waiting for TF. With no pose yet it goes out without one (or
    with the fake one, under `use_fake_depth_metadata_fallback`).

Each layer gets its own channel/`stream_id`, tagged with
`source`/`role`/`group` metadata so UE can route each frame to the right
material/viewport (base vs. overlay) -- same conventions as Gen1's
per-camera channel numbering (see that bridge's
`image_channel`/`depth_channel`/`mask_channel` parameters for precedent).
The bridge is a TCP **client** of UE's RMSS streaming server (param
`ue_stream_port`, default `30030`, same host as `ue_host`); connection is
kept alive by a dedicated reconnect-loop thread
(`_stream_reconnect_loop`), independent of the Remote Control WebSocket's
own reconnection -- frames are simply dropped (not queued) while
disconnected, since only the newest frame matters for a live feed.

**Important correction re: "detected objects" transport.** The Gen1
streaming protocol itself (`StreamHeader`/`StreamMessage`) carries **no
semantic labelling** -- its metadata is just `w`/`h`/`fmt`/`group`/`role`/
`stream_id`/`name`/`material_params`. In Gen1, the actual object semantics
(e.g. "segment ID 1 = cup, state = full") were pushed **separately** via
Remote Control calls (`UpdateCupInfo`/`UpdateButtonInfo`), correlated with
the mask stream only by convention, not carried in-band. This bridge does
the same: both layers carry pixel data only, while all detected-object
semantics (class, instance ID, 2D bounding box) are pushed as data on the
**existing detected-objects push** (§5.2.D, fed from §3.1.1's
`objects`/`box` fields), *not* on `InteractionPanel` (§5.2.C), which stays
reserved for the task/button dialog only. **Open/TBD:** the overlay layer's
forwarding code (§3.3.1) is implemented but still unexercised against a real
engine's wrist-camera output, since no real engine publishes to
`engine_overlay_topic` yet; the exact UE-side blur/composite mechanics
(how strong, whether it's a material parameter on the base layer or a
UE post-process) are also still undecided. §3.1.1's `objects[].box`
already covers the detection *semantics* independent of either.

**Optional C++ forwarder.** `rammp_ui_bridge_streaming`'s `camera_stream_node`
is a byte-for-byte wire-compatible C++ reimplementation of this channel's
forwarding (both layers) -- see `LANGUAGE_DECISION.md`'s "Where C++ would
actually help" section for the rationale (this is the one genuinely
CPU/memory-bandwidth-bound part of the bridge). It is its own independent
arbitration *server* for the overlay camera -- it hosts its own
`rammp_common_interfaces` `~/acquire_control`/`~/release_control` (the same
contract `mock_arm_driver`/`mock_base_driver`/`ui_bridge_node`'s own
`ui_control` use) and subscribes directly to the raw, shared
`engine_overlay_topic` (`EngineOverlayImage`, token included), validating
each frame's token against its own grant. It does not depend on
`ui_bridge_node` at all: the Orchestrator pushes this node the exact same
per-execution session token it pushes to `ui_bridge_node`'s `ui_control`
(see `rammp-orchestrator`'s `camera_stream_node` parameter and
`_push_execution_token`/`_push_system_execution_token`), so both nodes
validate the identical token independently and in parallel. Run
`ui_bridge_node` with `use_python_camera_streaming:=false` alongside it so
neither forwards a frame to UE twice -- with that flag `false`,
`ui_bridge_node` stops subscribing to any camera topic (scene color/depth,
engine overlay) at all, handling zero camera images itself
(`use_python_camera_streaming` defaults `true`, so `ui_bridge_node` alone
reproduces today's behaviour unchanged). It also forwards the fisheye layer
above, which `ui_bridge_node` does not.


#### B. System status (robot proprioception)

Arm joints, chair/base speed and status, and similar small/structured/
high-frequency telemetry -- pushed via Remote Control preset function
calls (not Gen1's own `setJoints`/`UpdateSystemState` names, see §3.4 for
why: `UpdateArmJointStates` instead), **not** the streaming channel,
since this is small structured data rather than bulk pixel payloads.
Sourced via direct **bridge ↔ hardware node** subscriptions (§3.4), not
through the Orchestrator's generic World State and not through any
engine -- this telemetry is always-on and independent of which engine
(if any) is currently active, unlike §3.3's per-engine camera.
**Implemented: arm joints** (§3.4) -- forwarded by joint name, not a
hardcoded skeleton-bone index array. **Open/TBD:** chair/base speed and
status -- a mock base driver exists (§3.4), but it only consumes
`TwistSetpoint` for resource arbitration and doesn't publish any
speed/odometry/status telemetry, so the concrete topic names/shapes
can't be pinned down until something does.


#### C. `InteractionPanel` -- task/capability prompt (renamed from "information")

A single JSON schema describing whatever dialog/popup UE should render for
the current task/capability context, letting UE build it dynamically
instead of hardcoding dialog layouts per action. Content (**as sent to
UE**):

- `title` (string)
- `message` (string) -- free-text status/instruction to show the user
- `buttons`: array of `{button_id, label, style}`, where `style` is one of
  `normal` / `warning` / `error`, and `button_id` is an opaque identifier
  the bridge assigns and later resolves when UE reports a button press
  (see §5.1)
- `progress` (optional): `{phase, pct, message, pausable}`, included at
  the pushing caller's own discretion (via `RequestUserInput`/
  `UpdateUserInputPanel`, §3.1.1); the bridge does not inspect or build
  this field itself, it just forwards whatever `panel_json` the caller
  supplied

**The bridge never builds `InteractionPanel` content itself anymore, nor
does it own any `button_id` mapping.** Earlier revisions of this section
described the bridge constructing panels from `ActionAvailability` and
owning a `button_id -> (Orchestrator call, params)` mapping it resolved
on each tap. That's gone along with the rest of the old Orchestrator-call
surface (§3.1): whichever caller holds `ui_control` (the Orchestrator's
own browse session, or an executing engine) builds its own complete
`panel_json` -- including every `button_id` and what pressing it should
mean to *that caller* -- and the bridge just pushes it to UE verbatim
(`UpdatePanel({"PanelJSON": ...})`) and later tells the caller which
`button_id` was pressed (§3.1.1's `RequestUserInput.result`/
`_try_resolve_active_input_goal`). The bridge resolves a `button_press`
only against the currently active goal's own `button_ids` (§5.1) -- it
has no independent notion of what any `button_id` means.

Since only one caller ever holds `ui_control` at a time (§3.1.1), this
channel always reflects exactly one coherent panel: the Orchestrator's
browse-session panel for the current selection whenever nothing is
executing, or the active engine's own panel (confirm dialog, live
progress with Pause/Cancel, result/error) for the whole duration of its
`execute_action` run. The transition between the two is seamless from
UE's point of view -- it just keeps rendering whatever `panel_json` was
last pushed, by whichever goal is currently open.

This is deliberately a superset that can express what an earlier revision
of this doc modeled as four separate functions (`UpdateSelection` i.e.
available actions as buttons, `UpdateProgress`, `UpdateActionResult`, and
`UpdateBridgeError` i.e. an error-styled panel) -- those are superseded by
pushing an appropriately-populated `InteractionPanel` instead. A single
unified, versionable JSON schema is easier for UE to parse generically
(build N buttons from an array) and to extend later (new optional fields)
than a growing set of bespoke RPC function signatures.

**Resolved -- see `docs/USER_INPUT_JSON_SCHEMA.md` for the full schema:**
the three questions originally left open here are now settled by what the
implementation actually does:
- Transport: a Remote Control function call, `UpdatePanel({"PanelJSON":
  "..."})` -- not the streaming channel.
- Exact JSON field names/casing: `title`/`message`/`buttons[]`
  (`button_id`/`label`/`style`)/`progress`/`style`, documented in full
  there, including every panel shape the system actually builds today.
- `detected_objects` stays separate (§5.2.D), never folded
  into `InteractionPanel`.
- The name `InteractionPanel` is kept as-is.


#### C.1 World state, and camera-feed visibility

Three further inbound functions are exposed on the preset and are not part of
any of the four channels above:

| Function | Parameters | Meaning |
|---|---|---|
| `UpdateWorldState` | `WorldStateJSON` (string) | A world-state snapshot for whatever UI surface renders one. The bridge does not build or inspect this payload |
| `OpenCameraFeed` | *(none)* | Ask the UI to show the camera feed |
| `CloseCameraFeed` | *(none)* | Ask the UI to hide it |

`OpenCameraFeed`/`CloseCameraFeed` take no parameters at all, and the receiver
records the requested state (`URammsBridgeSubsystem::IsCameraFeedOpen`) so a
widget created later starts in the right one. Neither the feed state nor the
last world state reads back over Remote Control, so a caller cannot confirm
either beyond the call succeeding.

#### D. Detected objects (Remote Control preset function)

Separate from `InteractionPanel`, the bridge pushes a raw-data feed over
the same Remote Control preset-function mechanism as §5.2.B (request/
response RPC over the WebSocket, `PUT /remote/preset/<preset>/function/
<FunctionName>`) -- not the streaming channel, since it's a small,
infrequent JSON payload rather than bulk pixel data:

| Function | Parameters | Pushed when |
|---|---|---|
| `UpdateDetectedObjects` | `DetectedObjectsJSON`: JSON-encoded string of `{stream_id, selected_instance_id, objects}`, where each object is `{instance_id, perception_class, box: {X,Y,Z,W}, centroid, source}` | The currently active `RequestUserInput` goal's `objects` list changes (§3.1.1's goal open, or any `UpdateUserInputPanel` call carrying an `objects` key) |

Mechanics (`_push_engine_objects` in the reference implementation):

1. There is no polling anymore. Objects reach the bridge purely as part
   of whichever `RequestUserInput` goal is currently open (§3.1.1) --
   either the goal's own initial `request_json.objects`, or a later
   `UpdateUserInputPanel` call's `request_json.objects`. The bridge has
   no independent notion of "the detected objects" outside of what the
   current goal says.
2. Every push sends the **full current list**, not a diff -- UE always
   receives a complete, self-consistent payload rather than incremental
   patches to reconcile.
3. Per-object JSON shape: `instance_id`/`perception_class`/`source` pass
   through as-is from whatever the caller supplied (`source` is `""`
   when the caller omitted it, meaning "unknown -- don't render"). The
   bridge does **not** fill in or infer `source` itself (e.g. from the
   goal's `engine_id`) -- it's purely caller-supplied per object, since a
   single goal's objects can mix both video channels (§3.1.1). `box` and
   `centroid` are each sent as a JSON **object** with `X`/`Y`(/`Z`/`W`)
   keys -- `box: {"X": x_min, "Y": y_min, "Z": x_max, "W": y_max}`,
   `centroid: {"X": x, "Y": y}` -- rather than a bare JSON array, because
   UE's `FDetectedObject.box`/`.centroid` are built-in `FVector4`/
   `FVector2D` properties and UE's JSON struct converter
   (`FJsonObjectConverter`) special-cases these core math structs to only
   accept a JSON string (`ImportText`) or a JSON object with named
   components -- a plain array is rejected outright (confirmed live
   against a real UE instance: `"Unable to import JSON value that is
   neither string nor object into Vector4 property box"`). `centroid` is
   `{"X": (x_min+x_max)/2, "Y": (y_min+y_max)/2}` in the same space as
   `box` -- the caller-supplied value if present, otherwise derived
   from `box` by the bridge itself. **Normalization:** when the caller
   supplies `"box_norm"`/`"centroid_norm"` (0-1 fraction of the source
   image's width/height, e.g. the Orchestrator's scene-camera objects,
   computed from `ObjectDetections.label_image`'s dimensions), the bridge
   forwards *those* as `box`/`centroid` instead of the pixel-space
   values -- so UE receives resolution-independent coordinates for any
   object that has them. Falls back to the legacy pixel-space
   `box`/`centroid` unchanged for objects that don't carry a
   `box_norm` (e.g. an engine's own overlay-camera objects, which have
   no associated image size to normalize against).
3a. `pose`/`size` (issue #7), if present, are forwarded as-is (no TF
   conversion) as `position_m`/`size_m`/`orientation`/`frame`/
   `time_since_detection_s` on the pushed object -- `frame` is always
   `"camera"`, so UE applies its own camera->world transform using the
   scene camera extrinsics it already receives separately (see
   `docs/USER_INPUT_JSON_SCHEMA.md` §3 for the exact shape/semantics).
   All four keys are omitted together (not sent as zeros) when there's no
   `pose`.
4. `selected_instance_id` is sent inside the same JSON payload as
   `objects` on every push, reflecting the goal's current
   `selected_instance_id` (§3.1.1).
5. `stream_id` is the top-level source of the whole push -- the caller's
   explicit `request_json`/`update`'s `"stream_id"` hint (§3.1.1) if
   given, otherwise `"scene"`/`"overlay"` when every object in the push
   shares one source, `""` if they're mixed, there are none, and no hint
   was given (e.g. a plain panel-only engine that's never sent any
   objects at all). The explicit hint exists specifically for an empty
   `objects` push (nothing to infer a source from) whose caller still
   knows which stream it represents -- the Orchestrator's own browse
   session always hints `"scene"`, even when clearing the screen.
   UE's `OnDetectedObjectsJson` delegate
   has no per-object notion of source, only this single top-level field
   -- each object's own `source` key is still included too, for forward
   compatibility, but UE's current widget only needs the top-level one.
6. The whole payload is JSON-encoded into a single `DetectedObjectsJSON`
   **string** parameter rather than sent as separate native Remote
   Control parameters, mirroring `UpdatePanel`'s `PanelJSON` convention
   (§5.2.B) -- UE's Remote Control function parameters are matched by
   name against the actual `UFUNCTION`'s own C++ signature
   (`RammsBridgeReceiver.h`: `void UpdateDetectedObjects(const FString&
   DetectedObjectsJSON)`), which takes exactly one string parameter that
   it JSON-decodes itself, not a structured `Objects`/`SelectedInstanceId`
   pair -- confirmed by UE's own debug log line (`[Bridge]
   UpdateDetectedObjects (...): <DetectedObjectsJSON content>`) coming
   through empty when the bridge previously sent the wrong parameter
   name/shape.

`box`+`source` together are UE's **sole** tap-to-select overlay mechanism
(§3.1.1's box note explains why a mask-based precise hit-test was dropped:
the freshest box may come from an engine's own camera, not a single
shared Perception mask) -- `source` tells UE which of its two video
channels (`camera/scene/color`, the §5.2.A base layer; or
`engine/overlay`, the
§5.2.A overlay layer) to draw/hit-test `box` against, since the two
channels are independent video feeds that can have different resolutions/
framings. It's acceptable for `box` to lag slightly behind the live video
between pushes -- fine for a food-prep/kitchen scene where objects don't
move fast -- rather than needing frame-exact sync with whatever's on
screen.

This is the channel any future per-object metadata should be added to --
`InteractionPanel` (§5.2.C) is deliberately not used for this data, since
it's keyed by `instance_id` on its own change-triggered cadence, not tied
to the task/button-dialog lifecycle.

### 5.3 Push semantics

- Detected-objects pushes are **event-triggered by the active goal**, not
  polled -- the bridge pushes the goal's current `objects`/
  `selected_instance_id` whenever a goal opens or an `UpdateUserInputPanel`
  call changes either (§5.2.D). There is no independent poll cadence to
  tune.
- `InteractionPanel` pushes are likewise **event-triggered** -- one push
  whenever the active caller's `panel_json` changes: on a
  `RequestUserInput` goal opening with a non-empty `panel_json`, or on
  each subsequent `UpdateUserInputPanel` call that includes one (e.g.
  after an `"object_tapped"` feedback, or the Orchestrator reclaiming
  `ui_control` and opening a fresh browse-session goal once an engine's
  `execute_action` run ends, §3.1.1).
- Camera stream and system-status pushes are inherently continuous/
  event-driven at whatever rate their ROS2 sources publish, once those
  sources are defined (see §5.2.A/B "Open/TBD").

## 6. Error handling requirements

- A single malformed/invalid UE command must not crash the node or stop
  subsequent commands from being processed (isolate failures per-command).
- A `button_press`/`select_object` referencing a `button_id`/`instance_id`
  the bridge no longer recognizes (no goal currently offering it, or a
  goal that's since moved on) must not crash the node or silently
  misbehave -- the bridge logs a warning and drops the command (§5.1),
  since there is no caller left to report it to.
- Loss of connectivity to any single ROS2 peer (§3.2 Camera, §3.3 Engine
  node, §3.4 Hardware node) must not crash the node or block pushes
  derived from the *other* peers -- each source's absence should degrade
  only its own UE channel (e.g. frozen/blank overlay video, stale system
  status) while the `RequestUserInput`-driven channels (`InteractionPanel`,
  detected objects) keep working normally, since they don't depend on
  any of those three peers.
- The UE WebSocket connection must reconnect automatically on drop
  (including re-registering the preset) without requiring the node to
  restart, and `~/ue_connection` must reflect disconnection promptly.

## 7. Not yet in scope

- **`box`/`source` on candidate objects are now implemented**
  (superseding the old `ObjectRecord`-extension gap this bullet used to
  describe): §3.1.1's `request_json.objects`/`UpdateUserInputPanel`
  carry `box`/`source` directly from whichever caller is active (the
  Orchestrator's own Perception-fed browse session, or an engine's own
  camera), with no separate upstream `rammp_orchestrator_interfaces`
  message change needed -- this superseded an earlier revision's "bridge
  subscribes directly to Perception" design.
- **Perception's start/stop lifecycle during an active task is an
  unconfirmed assumption, not a documented fact.** §3.1.1's design note
  assumes Perception may be paused/stopped while an engine is active (e.g.
  the scene camera's view is obstructed
  by the arm, or to free compute), which is why an active engine's own
  task-interactive candidates are offered via §3.1.1's direct
  `RequestUserInput` mechanism instead, rather than through Perception's
  base-layer feed. But nothing in this workspace currently starts/stops
  Perception's tracking session (`StartTracking.srv`/`StopTracking.srv`)
  -- not the Orchestrator, not this bridge -- so whatever node *does* own
  that decision, and the exact conditions under which it stops
  Perception, still needs to be confirmed before this behavior can be
  relied on.
- **Shared, token-gated overlay-camera topic (§3.1.1, §5.2.A) is now
  implemented**, but unexercised against a real engine --
  `engine_overlay_topic` (default `/engine_overlay/image_raw`,
  `rammp_ui_bridge_interfaces/EngineOverlayImage`) is subscribed to and
  forwarded exactly like the base layer once its token is verified
  against the bridge's `~/ui_control/{acquire_control,
  release_control,status}` arbitration endpoints; no real engine calls
  `acquire_control`/publishes to it yet, so only synthetic test traffic
  (acquire → good-token publish → wrong-token publish → release →
  stale-token publish) has verified the path. The scene camera side
  (§3.2, base layer) is resolved and implemented too: real topics
  subscribed to, frames forwarded to UE over the `ramms_tools` RMSS
  streaming protocol (a pip dependency, see README's Prerequisites
  section). The overlay layer's detected-object semantics (class,
  instance, box) are already covered by §3.1.1's `request_json.objects`
  independent of whether/when a real wrist-camera publishes.
- **§3.1.1's `RequestUserInput`/`UpdateUserInputPanel` are now
  implemented and exercised against a real engine.** Gated by the same
  `~/ui_control` grant as the overlay camera; synthetic test traffic
  (acquire token → goal with two candidate objects → two alternating
  object taps, each producing exactly one feedback message →
  `UpdateUserInputPanel` with a matching and then a mismatched token → a
  `button_press` completing the goal → a second goal rejected on a stale
  token) verified the mechanics first, and `fridge_ui_demo`
  (`rammp_orchestrator`'s `engine_node`) now drives it for a real
  confirm-dialog + held live-progress-panel `execute_action` flow
  end to end (§3.1.1) -- live-verified via `mock_ue`'s HTTP API.
- **Arm joint states for §5.2.B (§3.4 Hardware node) are now
  implemented**, forwarding `arm_joint_states_topic` (default
  `/joint_states`) by joint name (not a hardcoded skeleton-bone index
  array like the Gen1 prototype's `set_ui_joints`), as a Remote Control
  call (`UpdateArmJointStates`). Verified via an in-process live smoke
  test (populated `JointState` forwards with matching names/correctly
  degree-converted positions; an empty one, matching the real shape of
  sheppy's `arm_mock`, forwards as empty arrays without error) and
  against the jetson's live `arm_mock` directly (confirmed running,
  publishing `/joint_states`) -- but the bridge's own copy deployed on
  that jetson predates this session's commits, so full end-to-end
  verification over the live ROS graph (jetson-deployed bridge ↔
  jetson-deployed mock ↔ real UE) is still pending a redeploy. **Chair/
  base speed and status, the other half of §5.2.B, remains unimplemented**
    -- a mock base driver now exists
    (`rammp_orchestrator/ros/mock_base_driver_node.py`), but it only
    consumes `TwistSetpoint` for resource arbitration and publishes no
    speed/odometry/status telemetry, so there's still nothing for the
    bridge to subscribe to.
- Joint-state → UE skeleton **mapping is now name-keyed, not a hardcoded
  index layout.** The Gen1 prototype's `set_ui_joints` hardcoded a
  53-element float array keyed to fixed skeleton-bone indices, specific
  to its one chair+arm robot -- as previously noted here, that doesn't
  carry over. §3.4/§5.2.B's `_forward_arm_joint_states` instead forwards
  whatever `name`/`position` pairs the arm's `JointState` message
  contains, letting UE's own blueprint resolve each name to a bone; the
  bridge needs no per-robot joint layout at all for this to work.
- **Idle/default `InteractionPanel` content is undefined.** The
  `hibernate` note (§3.1.1) says the bridge clears the panel "or replaces
  it with whatever default/idle panel state is defined" once the
  Orchestrator returns to Browse mode -- but no such default panel (what
  title/message/buttons, if any, UE shows when nothing is selected and no
  task is running) has actually been specified yet. Needed before the
  bridge's startup/idle behavior is fully defined, not just its
  task-in-progress behavior.
- **Action button labels** -- still a real gap, now entirely contained
  within the Orchestrator (not the bridge or any interface package): its
  internal `ActionAvailability` dataclass carries only `action_id`, not
  the human-readable `ActionSpec.label` the Orchestrator already has at
  registration time, so the browse-session panel it builds
    (`_build_selected_panel`) currently shows raw `action_id`s as button
  labels instead of real text. Fixing it is a same-repo Orchestrator-core
  change (add a `label` field to `ActionAvailability`, thread it through
  to the button-building code) -- no bridge change and no
  `rammp_orchestrator_interfaces` change needed, since `ActionAvailability`
  was never a ROS message in the first place.

