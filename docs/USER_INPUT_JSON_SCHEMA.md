# `RequestUserInput` / `UpdateUserInputPanel` JSON Schema (`request_json` / `result_json` / `feedback_json`)

**Status: authoritative reference.** This documents the full JSON contract
carried by `rammp_ui_bridge_interfaces`'s `RequestUserInput.action` and
`UpdateUserInputPanel.srv` -- every field inside `request_json`,
`result_json`, and `feedback_json`, including the candidate-object shape
and the currently-selected-instance field -- reconciled with what
`ui_bridge_node.py` (`parse_request_json()`, `panel_button_ids()`,
`_on_request_user_input_execute()`/`_on_update_user_input_panel()`,
`_push_engine_objects`, `_try_resolve_active_input_goal`) actually sends
and parses.

All three (`request_json`, `result_json`, `feedback_json`) are JSON
**strings** (not nested messages) -- ROS2 messages don't support
open-ended/variant payloads, and this needs to be easy for UE's Remote
Control API and Blueprint JSON parsing to consume generically without a
schema migration every time a new panel/object shape is needed.

---

## 1. Where each field lives on the wire

| Interface | Field | Direction | Shape |
|---|---|---|---|
| `RequestUserInput.action` | `request_json` | goal (engine -> bridge) | §2 |
| `RequestUserInput.action` | `result_json` | result (bridge -> engine) | §4 |
| `RequestUserInput.action` | `feedback_json` | feedback (bridge -> engine) | §5 |
| `UpdateUserInputPanel.srv` | `request_json` | request (engine -> bridge) | §2 (update semantics) |

`UpdateUserInputPanel` is called any number of times while a
`RequestUserInput` goal is active, to change what's displayed without
completing or restarting the goal (e.g. after an `object_tapped` feedback,
to update the message and highlight the new selection). It has no result
field of its own -- it returns the ordinary `bool accepted, string message`
service-response pair.

**Transport for the `panel_json` value:** a Remote Control function call,
`UpdatePanel({"PanelJSON": "<json string>"})` -- not the streaming channel.
(the argument is `PanelJSON`; UE resolves parameter names case-insensitively,
so `PanelJson` works too, but a genuinely unrecognised name is dropped
silently and the function then receives an empty string -- which for
`UpdatePanel` clears the panel instead of updating it, with HTTP 200 and no
error reported.)
Confirmed in `ui_bridge_node.py` (both `_on_request_user_input_execute()`
and `_on_update_user_input_panel()` end with
`self.ue.call_function("Update Panel", {"PanelJSON": panel_json})` whenever
a `panel_json` key is present); panels are small/sporadic enough that this
was never revisited. Note the bridge never constructs this string itself --
it relays whatever `panel_json` the caller (Orchestrator or engine)
supplied verbatim; see §6.2 for who actually builds panel content.

**Full-replace semantics:** every push replaces the entire panel/candidate
list/selection it targets -- there is no diffing/patching. The bridge's own
`_active_input_goal["button_ids"]` tracking (used to validate a later
`button_press`/`object_tapped` feedback against the panel actually shown)
is likewise fully replaced on each push, from `panel_button_ids()`'s fresh
extraction of whatever new `panel_json` was supplied -- never merged with
the previous one.

---

## 2. `request_json` -- goal (`RequestUserInput`) and update (`UpdateUserInputPanel`)

```jsonc
{
  "panel_json": "string",      // optional -- an InteractionPanel-shaped JSON *string* (§6)
  "objects": [ /* §3 */ ],      // optional -- candidate objects the user can tap
  "selected_instance_id": "string"  // optional -- one of objects[].instance_id to highlight
}
```

All three keys are optional at the schema level, but the two call sites
enforce different presence rules:

- **`RequestUserInput.Goal.request_json`:** at least one of `panel_json` /
  `objects` must be non-empty (a goal with neither would show/offer
  nothing). `selected_instance_id` may be set up front to start with an
  object already highlighted (e.g. resuming a prior partial selection).
- **`UpdateUserInputPanel.Request.request_json`:** every key is optional and
  independent -- **key presence, not a separate bool flag, signals "update
  this aspect."** A present key replaces that aspect entirely (panel,
  candidate list, or highlighted selection); an absent key leaves it
  unchanged. Sending `{}` is valid (a no-op update) but pointless.

Bridge behavior while a `RequestUserInput` goal is active:
1. If `request_json`'s `panel_json` is non-empty, push it to UE's
   `InteractionPanel` channel immediately -- this **takes over** whatever
   the Orchestrator-driven selection panel was showing. Once the goal
   ends, the bridge reverts to that cached selection/idle state right
   away, then (moments later, once the Orchestrator reclaims `ui_control`
   at the end of the `execute_action` run) replaces it again with a
   freshly re-queried panel reflecting any World State changes the action
   made -- see §7.3 and `docs/NODE_INTERFACE.md` §5.2.C's "Engine-driven
   override" note.
2. If `request_json`'s `objects` is non-empty, push them to UE's
   `UpdateDetectedObjects` channel along with the current
   `selected_instance_id`, exactly like any other detected-objects push --
   tappable the same way base-layer objects are. Each object's own
   `source` key (§3) tells UE which video channel it's tappable against.
3. **An object tap does not complete the goal.** The user may tap several
   different candidates in a row while deciding; each tap is reported to
   the engine as an `{"event_type": "object_tapped", ...}` feedback message
   instead (§5), and the bridge's own notion of "currently highlighted"
   updates to match. The engine decides what to do about each tap --
   typically calling `UpdateUserInputPanel` with a `selected_instance_id`
   key to reflect the new choice back to the user -- without the goal
   ending. The goal only completes when UE reports a `button_press`
   matching one of the current panel's `button_id`s (§6.3), at which point
   the engine already knows (from the feedback stream) which object, if
   any, is selected, and the pressed `button_id` tells it what to do with
   that selection.
4. The engine can cancel the goal at any time (e.g. it no longer needs the
   answer); the bridge then withdraws whatever panel/objects it had pushed
   on the engine's behalf and reports `{"status": "cancelled"}` (§4).
5. Only one engine can have a goal active at a time, matching the
   Orchestrator's own one-engine-executing-at-a-time invariant -- a second
   concurrent goal is rejected by the bridge, as is any goal whose `token`
   doesn't match the current `~/ui_control` grant.

---

## 3. Candidate object shape (`objects[]`)

```jsonc
{
  "instance_id": "string",         // opaque, unique within this one goal
  "perception_class": "string",    // e.g. "cup", "food" -- engine-defined, opaque to UE
  "box": [0.0, 0.0, 0.0, 0.0],       // [x_min, y_min, x_max, y_max] in the pixel space of
                                   // whichever video channel `source` names
  "centroid": [0.0, 0.0],           // optional -- [x, y] tap-marker point in the same pixel
                                   // space as `box`; omit to let the bridge derive it as
                                   // [(x_min+x_max)/2, (y_min+y_max)/2] (see below)
  "source": "scene" | "overlay",   // which video channel `box` is relative to --
                                   // "scene" (the shared scene/RGBD camera, §3.2) or
                                   // "overlay" (the calling engine's own camera stream, §3.3.1)
  "pose": {"x":0.0,"y":0.0,"z":0.0,"qx":0.0,"qy":0.0,"qz":0.0,"qw":1.0},
                                   // optional (issue #7) -- the object's 3D pose, in the scene
                                   // camera's own optical frame (e.g.
                                   // `ObjectDetections.header.frame_id`); omit entirely for a
                                   // 2D-only candidate. Matches
                                   // `core.interfaces.ObjectRecord.last_pose`'s shape 1:1 so
                                   // callers like the Orchestrator's own browse session
                                   // (`_browse_objects_list`) can forward it unchanged. Sent to
                                   // UE as-is (camera-frame) -- UE applies its own
                                   // camera->world transform (it already has the scene
                                   // camera's extrinsics, pushed separately, see §7/issue #8),
                                   // so this bridge does not TF-convert it itself.
  "size": {"x":0.0,"y":0.0,"z":0.0}, // optional -- full box extent (metres) along `pose`'s own
                                   // axes; ignored if `pose` is absent
  "pose_frame_id": "string"        // optional, currently unused by this bridge -- accepted for
                                   // forward-compatibility/caller bookkeeping only; `pose` is
                                   // always forwarded to UE in the scene camera's own frame
                                   // regardless of this value
}
```

This is the minimum UE needs to render and hit-test a tappable box -- it is
**not** `ObjectRecord` (an Orchestrator/world-state concept). `source` lets
a single goal mix objects from both video channels (though in practice
each caller today always uses one consistently -- the Orchestrator's own
browse session always sends `"scene"`, since its objects come from
Perception/World State; an engine's own `ObjectChoice`s default to
`"overlay"`, since that's the common case of tapping on the engine's own
camera, but an engine may send `"scene"` per-object instead if it's
reusing World State boxes rather than publishing its own camera). `source`
is omitted/`""` only on objects a caller failed to tag -- UE should treat
that as "unknown, don't render" rather than guessing.

**Key presence/defaults, concretely (`_push_engine_objects`/`_object_centroid`
in `ui_bridge_node.py`):**

| Key | Required? | Default if absent |
|---|---|---|
| `instance_id` | no | `""` |
| `perception_class` | no | `""` |
| `box` | no | `[0.0, 0.0, 0.0, 0.0]` |
| `centroid` | no | derived from `box` as `[(x_min+x_max)/2, (y_min+y_max)/2]` |
| `source` | no | `""` (UE treats this as "unknown, don't render") |
| `pose` / `size` | no | omitted -- object has no 3D info (issue #7) |

Every key is parsed leniently (missing keys fall back to the defaults
above rather than rejecting the whole object/goal) -- the bridge only
rejects a goal outright if **both** `panel_json` and `objects` are
entirely absent/empty (§2). `centroid` exists as an explicit key (rather
than always deriving it) so a caller whose tappable region isn't a simple
box-center (e.g. an irregular/asymmetric object) can supply a more
accurate marker position; most callers can omit it and get the sane
box-center default.

Note: when this same shape reaches UE over the `UpdateDetectedObjects`
Remote Control function (`docs/NODE_INTERFACE.md` §5.2.D), `box` and
`centroid` are **not** sent as these bare `[...]` arrays -- the bridge
re-encodes each as a JSON object (`{"X":.., "Y":.., "Z":.., "W":..}` /
`{"X":.., "Y":..}`) because UE's `FJsonObjectConverter` only accepts a
JSON string or object (never a bare array) into its built-in
`FVector4`/`FVector2D` struct properties. That re-encoding is purely a
UE-facing wire detail -- the engine-facing schema documented here (plain
arrays) is unaffected.

When `pose` is present, UE additionally receives (per-object, issue #7):
`position_m` (`{"X","Y","Z"}`, metres, `pose`'s position passed straight
through, in the scene camera's own frame), `size_m` (`{"X","Y","Z"}`,
`size` passed straight through), `orientation` (`{"X","Y","Z","W"}`,
`pose`'s quaternion passed straight through), `frame` (always `"camera"`
-- the `"camera"`/`"world"` enum's `"camera"` value, telling UE to apply
its own scene-camera->world transform rather than treating the position
as already world-relative), and `time_since_detection_s` (`now -
last_seen`, clamped to `>= 0`; only present if the caller supplied a
`last_seen` epoch timestamp). All four keys are omitted together -- never
sent as zeros -- if there's no `pose`.

---

## 4. `result_json` -- `RequestUserInput` result

```jsonc
{"status": "button", "button_id": "string"}   // user pressed one of panel_json's buttons
```
```jsonc
{"status": "cancelled"}                       // engine cancelled the goal before that happened
```

`status` is the only key guaranteed present; `button_id` is present iff
`status == "button"`.

---

## 5. `feedback_json` -- `RequestUserInput` feedback

Sent once per tap on an object or on a camera image while the goal is
still active, never after `result_json` is sent. A tap does NOT complete
the goal by itself (§2, point 3).

```jsonc
{
  "event_type": "object_tapped",
  "instance_id": "string",
  "stream_id": "string",          // optional: which camera or view (see below)
  "tap_point": [412.5, 233.25],   // optional: [x, y] where on that camera's image
  "image_size": [1280, 720]       // optional: [width, height] of that image
}
```

`event_type` is `"object_tapped"`, `"image_tapped"`, or
`"non_object_tapped"` (both below); the key exists so future event types
(e.g. a drag/gesture) can be added without a new feedback field. Ignore
the ones you don't handle.

- `stream_id`: present when UE knows where the object was tapped. Its form
  depends on where the tap was, so don't compare it with your objects'
  `source` directly; to learn a tapped object's camera, look it up by
  `instance_id`.
  - A tap on a camera image (`tap_point` present) carries that camera's
    stream id: `"camera/scene/color"` for `source` `"scene"`,
    `"engine/overlay"` for `source` `"overlay"`. This is the image
    `tap_point` is in.
  - A tap in the 3D view carries the object's own `source` (`"scene"`,
    `"overlay"`).
- `tap_point` and `image_size`: present, always together, only when the
  tap was on a camera image. A tap in the 3D view carries neither, so
  their presence says the user tapped the picture, and where.
  - `tap_point` is `[x, y]` in pixels of that camera's frame. The origin
    is the top-left corner, x right, y down: the same space as the `box`
    and `centroid` you send in `objects`. The values are floats, clamped to
    the frame.
  - `image_size` is `[width, height]` of the frame the point is in (the
    camera's streamed resolution). Use it to normalize the point, or to
    rescale it to another image of the same camera.
- All three are optional additions. Read them with `.get()` and fall back
  to `instance_id` alone.

A tap on a camera image away from every object you offered (or with no
`objects` at all) is reported as `image_tapped`, so the user can point at
a place that has no box:

```jsonc
{
  "event_type": "image_tapped",
  "stream_id": "engine/overlay",  // optional: the camera whose image was tapped
  "tap_point": [232.6, 300.1],    // always: [x, y], as above
  "image_size": [640, 360]        // always: [width, height], as above
}
```

- UE sends these from the camera overlay only (your own overlay feed,
  `"engine/overlay"`, or the scene camera shown there,
  `"camera/scene/color"`), so open it (`SetEngineOverlayVisible`) to get
  them.
- It does not change the selection: the highlighted object stays as it
  was until you send a new `selected_instance_id`.
- A tap on a box you offered is still `object_tapped`.

A tap off everything else -- the 3D view away from every object, or a
non-button area of the panel -- has no pixel at all and is reported as
`non_object_tapped` (rammp-org/rammp-UI-bridge#28):

```jsonc
{
  "event_type": "non_object_tapped",
  "stream_id": "scene"  // optional: present only if UE sent one
}
```

- Same "does not change the selection" rule as `image_tapped` -- this is
  purely feedback. Whether a tap with nothing under it should deselect is
  a decision for whoever holds the goal (e.g. the Orchestrator's own
  browse session, rammp-org/rammp-orchestrator#24), not this bridge.
- This is UE's own "tap off to deselect" gesture; the lack of a
  `tap_point` (as opposed to `image_tapped`'s pixel) is what identifies it.

---

## 6. `panel_json`'s own schema (the `InteractionPanel` object)

`panel_json` (wherever it appears -- `request_json["panel_json"]` on
either interface) is itself a JSON string holding this object:

```jsonc
{
  "title": "string",                // panel heading; "" is valid (e.g. idle panel)
  "message": "string",               // free-text status/instruction body; "" is valid
  "buttons": [ /* Button, see §6.3 */ ],   // always present, possibly empty []
  "progress": { /* Progress, see §6.4 */ },  // OPTIONAL -- omitted entirely when not provided
  "style": "normal" | "warning" | "error"  // OPTIONAL panel-wide style -- omitted when "normal" (the default)
}
```

### 6.1 Notes

- `buttons` is **always present** (defaults to `[]`), even for a pure status
  panel with no buttons (e.g. the idle panel, §7.1).
- `progress` is **only present when non-null** -- the key is omitted
  entirely rather than sent as `null`, so UE-side code can use simple key
  existence checks.
- `style` is **only present when not `"normal"`** -- i.e. absence of the key
  means `"normal"`. `"warning"` and `"error"` are reserved/valid at the
  schema level (same enum as per-button `style`, §6.3); no current
  Orchestrator/engine code path emits `"warning"`, and `"error"` is only
  available for an engine's own custom `panel_json` to use directly (§6.2)
  since no Orchestrator-built panel sets a style today.
- No panel-level `version`/`schema_version` field exists today. Not adding
  one preemptively -- see §8 for how additive-only evolution is handled
  instead.

### 6.2 Who produces each panel

`ui_bridge_node.py` itself never builds panel *content* -- it only
relays/validates whatever `panel_json` a caller supplies and pushes it to
UE as-is. Panel content is built entirely on the `rammp-orchestrator`
side, by two different functions depending on panel kind:

| Panel kind | Producer |
|---|---|
| Idle panel (nothing selected) / selection panel (object selected, showing its actions) | `rammp-orchestrator`'s `orchestrator_node.py`: `_build_idle_panel()`/`_build_selected_panel()`, pushed via the Orchestrator's own `UiBridgeBrowseSession` |
| Progress panel (while an engine's `execute_action` is running) | `rammp-orchestrator`'s `engine_node.py`: `_progress_panel()`, pushed by the executing engine's own `EngineNode` wrapper via `UiBridgeProgressSession` -- see §6.4 |
| Engine-driven custom panels (an engine's own `RequestUserInput`/`UpdateUserInputPanel` goal, e.g. a confirm-before-action prompt) | the engine's own script/node, already `InteractionPanel`-shaped |

There is **no dedicated "result" or "error" panel** in the current
implementation. When an `execute_action` run ends, `engine_node.py` simply
ends its `UiBridgeProgressSession` (`ui_session.finish()`), which releases
`ui_control` back to the Orchestrator; `_on_ui_acquire_control`'s reclaim
then re-runs `select_object` for whatever's still selected and pushes a
fresh idle/selection panel (`docs/NODE_INTERFACE.md` §3.1.1) -- there is no
separate "SUCCEEDED"/"FAILED" panel shown in between. An engine is free to
push its own custom result/error panel via its own `RequestUserInput` goal
if it wants that UX, but no current engine (including the mock ones) does
so today.

### 6.3 `buttons[]` -- `Button` object

```jsonc
{
  "button_id": "string",   // opaque identifier, see §6.3.1 for ID conventions
  "label": "string",       // text UE renders on the button
  "style": "normal" | "warning" | "error"   // always present (not optional, unlike the panel-level style)
}
```

- `button_id` is **opaque to UE** -- it's a free-form string UE must echo
  back verbatim in a `button_press` event (§5.1 of `NODE_INTERFACE.md`); UE
  attaches no meaning to its contents.
- Per-button `style` is **not always present**: `engine_node.py`'s
  `_progress_panel()` buttons (Pause/Resume/Cancel) always include it, but
  `orchestrator_node.py`'s `_build_selected_panel()` buttons
  (`action:...`/`deselect`) omit `style` entirely -- UE should treat an
  absent per-button `style` the same as an absent panel-level `style`:
  default to `"normal"`.
- There is no `disabled`/`icon`/`subtitle`/similar per-button field today --
  not implemented, not currently needed by any existing panel.

#### 6.3.1 `button_id` conventions (bridge-internal, not UE-visible semantics)

`orchestrator_node.py`'s `_browse_on_button()` (the only handler for
buttons on the Orchestrator's own idle/selection panels) only ever
recognizes `action:<engine_id>:<action_id>` and `deselect`; anything else
logs `unknown button_id` and falls back to the idle panel.
Pause/Resume/Cancel buttons are instead generated and resolved entirely by
the *executing engine itself* while it owns a live progress panel
(`engine_node.py`'s `_progress_panel()`/`poll_button()`), using the bare
ids `pause`/`resume`/`cancel` -- not a `control:`-prefixed form -- and are
resolved by calling the engine's own `pause()`/`resume()`/`cancel()`
directly, not via the Orchestrator's `~/control` service. `~/control`
still exists as an Orchestrator service (e.g. for a non-UI/CLI caller),
but no UI-bridge button press currently routes through it. There is also
no current `dismiss`/error-panel button, since no error panel is produced
today (§6.2).

An engine's own `panel_json` (via `RequestUserInput`) is free to use
whatever `button_id` strings it wants -- they only need to be unique within
that one panel and are resolved against that engine's own goal, never
against this table.

| `button_id` | Meaning | Resolved as |
|---|---|---|
| `action:<engine_id>:<action_id>` | one specific available action on the currently selected object | `orchestrator_node.py`'s `_browse_on_button()` -> `execute_action(engine_id, action_id, params)` |
| `deselect` | "back"/deselect the current object | `orchestrator_node.py`'s `_browse_on_button()` -> `deselect()` |
| `pause` | pause the in-progress action (while the executing engine owns the live progress panel) | `engine_node.py`'s pacing loop, via the engine's own `pause()` -- not an Orchestrator RPC |
| `resume` | resume a paused action (same context as `pause`) | the engine's own `resume()` |
| `cancel` | cancel the in-progress action (same context as `pause`) | the engine's own `cancel()` (mirrors what `~/control` CANCEL would do, but called directly) |

For `action:...`/`deselect`, the Orchestrator keeps a parallel,
JSON-external `button_id -> (engine_id, action_id, suggested_params)`
mapping (`orchestrator_node.py`'s `_browse_action_buttons`, built
alongside each `_build_selected_panel()` call) to resolve a tap -- **this
mapping is never part of `panel_json`/sent to UE**, it's rebuilt
Orchestrator-side on every panel push. For `pause`/`resume`/`cancel`,
there is no separate mapping at all -- a button press always ends the
goal (reported via `result_json`'s `{"status": "button", "button_id": ...}`,
§4), and `UiBridgeProgressSession`/`engine_node.py`'s `poll_button()`
interpret those three literal strings directly, reopening a fresh goal
afterward to keep the live progress panel showing.

### 6.4 `progress` object (optional)

Same field shape as `rammp_orchestrator_interfaces/action/ExecuteAction`'s
feedback message (`phase`/`pct`/`message`/`pausable`), but it does **not**
arrive in the panel via that feedback channel -- the Orchestrator-relayed
`ExecuteAction` feedback is only logged today (`docs/NODE_INTERFACE.md`
§3.1.1), not rendered. Instead, an engine that wants a live progress panel
holds `ui_control` for the whole `execute_action` run (§2.1 of
`ENGINE_UI_INTEGRATION_GUIDE.md`) and includes this `progress` object
itself inside the `panel_json` it pushes via its own `RequestUserInput`
goal / `UpdateUserInputPanel` calls, one push per step:

```jsonc
{
  "phase": "string",     // e.g. "approach", "grasp" -- engine-defined, opaque to UE
  "pct": 0.0,            // float, 0.0-1.0 (a fraction, not a percentage) --
                         // matches ExecuteAction.Feedback.progress.pct and
                         // Unreal's native UProgressBar::Percent, which also
                         // takes a 0.0-1.0 fraction -- UE can bind this field
                         // straight to a ProgressBar widget's Percent with no
                         // conversion
  "message": "string",   // human-readable status text for this progress tick
  "pausable": true        // bool -- whether a Pause button should currently be offered
}
```

Only ever present in an engine-pushed panel while it's running its own
live-progress session; absent on the bridge's own idle/selection/error
panels, which never set this field.

**Known, documented exception to the 0.0-1.0 convention:** `fridge_ui_demo`
(`rammp-orchestrator`'s `mocks/engines/fridge_ui_demo.py`) yields `pct` on a
**0.0-100.0** scale instead, because the specific UE panel widget driving
that demo binds `pct` to a `Percent (0-100)` field rather than a
`UProgressBar::Percent` (0.0-1.0) one. Neither `engine_node.py` nor the
bridge rescales/validates `pct` -- whatever float a script yields is
forwarded as-is all the way to `panel_json`, so this is a per-engine,
script-local choice, not something the wire schema itself enforces. A
future engine author copying an existing script as a template should check
which scale the specific UE widget it targets expects, rather than
assuming 0.0-1.0 universally. `engine_node.py`'s own CLI-log line
(`_publish_paced_progress`) is the one place that has to special-case
this: it treats any `pct > 1.0` as already being on a 0-100 scale purely
for its own human-readable log formatting, and this detection is a
one-off heuristic for that log line only -- it is **not** forwarded into
`panel_json` or otherwise propagated, so UE itself never sees a rescaled
value, only whatever the engine's script originally yielded.

---

## 7. Worked examples

### 7.1 Idle panel (nothing selected)
```json
{"title": "", "message": "Select an object or action to begin.", "buttons": []}
```

### 7.2 Selection panel (object just selected, showing its available actions)
```json
{
  "title": "fridge_1",
  "message": "What would you like to do?",
  "buttons": [
    {"button_id": "action:fridge_ui_demo:open", "label": "open", "style": "normal"},
    {"button_id": "deselect", "label": "Deselect", "style": "normal"}
  ]
}
```

### 7.3 In-progress action panel (with pause/cancel + progress)

Built by `engine_node.py`'s `_progress_panel()` (§6.2/§6.3.1) -- note the
real `button_id`s are bare `pause`/`resume`/`cancel` (not `control:`-
prefixed), and only `Pause`+`Cancel` are shown while running (`Resume`
replaces `Pause` only once actually paused -- see `_progress_panel`'s
`paused` branch):

```json
{
  "title": "fridge_ui_demo: open",
  "message": "opening door",
  "buttons": [
    {"button_id": "pause", "label": "Pause", "style": "normal"},
    {"button_id": "cancel", "label": "Cancel", "style": "warning"}
  ],
  "progress": {"phase": "opening", "pct": 0.4, "message": "opening door", "pausable": true}
}
```

### 7.4 What the user actually sees after the action ends

There is no distinct "result" or "error" panel in the current
implementation (see §6.2). What actually happens: the engine's
`UiBridgeProgressSession.finish()` releases `ui_control`; the Orchestrator
reclaims it and re-runs `_build_selected_panel()` (or `_build_idle_panel()`
if nothing is selected / the object is no longer selectable), which is
exactly the same shape as §7.2, e.g.:

```json
{"title": "fridge_1", "message": "select an action", "buttons": [{"button_id": "deselect", "label": "Deselect"}]}
```

If `fridge_1`'s `open` action is no longer available after opening
(because the manifest only offers `open` while closed), that button is
simply absent from the refreshed panel -- there is no separate
success/failure indicator shown to the user today beyond that action
list changing. An engine that wants an explicit result/error panel (e.g.
a "SUCCEEDED"/"FAILED" message, or an `"error"`-styled panel with a
`dismiss` button) is free to push one via its own `RequestUserInput`
goal before releasing `ui_control` -- the shape would be an ordinary
`InteractionPanel` per §6 -- but no current engine (including the mock
ones) does this.

### 7.5 Engine-driven custom panel, panel-only (`RequestUserInput.Goal.request_json`, confirm-before-action)

Shown unescaped, i.e. as Python/JSON values before `json.dumps()` is
applied at each string-field boundary (`request_json` itself, and its
nested `panel_json` string):

```jsonc
// request_json's decoded value:
{
  "panel_json": "{\"message\": \"Open the fridge door?\", \"buttons\": [{\"button_id\": \"yes\", \"label\": \"Yes\", \"style\": \"normal\"}, {\"button_id\": \"no\", \"label\": \"No\", \"style\": \"normal\"}]}"
}

// and panel_json's own decoded value:
{
  "message": "Open the fridge door?",
  "buttons": [
    {"button_id": "yes", "label": "Yes", "style": "normal"},
    {"button_id": "no", "label": "No", "style": "normal"}
  ]
}
```
(`title` omitted entirely here -- the schema treats a missing `title`/
`message` key the same as an empty string; the Orchestrator/engine-side
panel builders (`_build_idle_panel()`/`_build_selected_panel()`/
`_progress_panel()`, §6.2) always include both explicitly, but
engine-authored JSON isn't required to.)

### 7.6 Engine-driven panel + tappable objects (`RequestUserInput.Goal.request_json`, pick-place UI demo)
```jsonc
// request_json, unescaped for readability:
{
  "panel_json": "{\"message\": \"Tap an item to pick up\", \"buttons\": [{\"button_id\": \"cancel\", \"label\": \"Cancel\", \"style\": \"warning\"}]}",
  "objects": [
    {"instance_id": "cup_1", "perception_class": "drink", "box": [40.0, 80.0, 140.0, 260.0]},
    {"instance_id": "apple_1", "perception_class": "food", "box": [200.0, 100.0, 300.0, 240.0]},
    {"instance_id": "bottle_1", "perception_class": "drink", "box": [360.0, 60.0, 440.0, 280.0]}
  ]
}
```

### 7.7 `feedback_json` -- user taps `apple_1`
```json
{"event_type": "object_tapped", "instance_id": "apple_1"}
```

### 7.8 `UpdateUserInputPanel.Request.request_json` -- reflect that tap back (panel + selection, objects unchanged)
```jsonc
{
  "panel_json": "{\"message\": \"apple_1 selected -- press Confirm to continue.\", \"buttons\": [{\"button_id\": \"confirm\", \"label\": \"Confirm\", \"style\": \"normal\"}, {\"button_id\": \"cancel\", \"label\": \"Cancel\", \"style\": \"warning\"}]}",
  "selected_instance_id": "apple_1"
}
```
(`objects` key omitted entirely -- the candidate list stays as it was;
only `panel_json`/`selected_instance_id` are being replaced here.)

### 7.9 `result_json` -- user presses Confirm
```json
{"status": "button", "button_id": "confirm"}
```

### 7.10 `result_json` -- goal cancelled instead
```json
{"status": "cancelled"}
```

---

## 8. Extensibility / versioning

No schema-version field exists anywhere in `request_json`/`result_json`/
`feedback_json`/`panel_json`. Evolution is additive-only by convention:

- New optional keys may be added to any of these objects (the top-level
  `request_json` envelope, the panel object, the `Button` object, the
  candidate-object shape, or `progress`) at any time -- both the bridge's
  own code and UE's parser must treat unknown/missing keys as "not
  present" (default), never as an error.
- Removing or renaming an existing key is a breaking change and must be
  coordinated with the UE-side Blueprint/C++ parser explicitly (out of
  scope for this document -- that's a UE-repo concern).
- `parse_request_json()` (the bridge-side parser for `request_json`) and
  `panel_button_ids()` (the parser used to detect an engine's own panel's
  button IDs for dispatch-priority matching) both tolerate malformed/
  non-dict JSON by returning `{}` (or an empty set, for
  `panel_button_ids()`) rather than raising -- new top-level keys are
  always safe to add from the engine side without touching either parser.

---

## 9. Open items intentionally NOT resolved here

Carried over from `NODE_INTERFACE.md` §5.2.C, still genuinely open (not
schema questions, so out of scope for this doc):

- Whether `detected_objects` pushes should ever fold into this
  scheme -- **no**, per §5.2.D, they remain a separate `UpdateDetectedObjects`
  call, keyed by its own change-triggered cadence rather than the
  task/button-dialog lifecycle.
- `ActionSpec` has no `label` field yet, so `orchestrator_node.py`'s
  `_build_selected_panel()` falls back to the raw `action_id` as the
  button label (§6.2) -- a real UX label field is a future
  `CapabilityManifest` change, not a `panel_json` schema change.
- The overlay-camera / engine-driven panel path (§3.3.2 of
  `NODE_INTERFACE.md`) is implemented and now exercised by a mock engine
  too (`pick_place_ui_demo.py`'s `pick` action sends `request_json` with a
  non-empty `objects` list, §7.6), but still not exercised against a
  **real** engine -- functionally orthogonal to this schema, which is
  already fully exercised via the engine-driven `panel_json`-only case
  (fridge UI demo) and the `panel_json` + `objects` case (pick-place UI
  demo).

---

## 10. Source references

- `rammp-UI-bridge/rammp_ui_bridge/rammp_ui_bridge/ros/ui_bridge_node.py`:
  `parse_request_json()` (request_json parser), `panel_button_ids()`
  (panel button-id parser), `_push_engine_objects` (objects[] -> UE
  forwarder), `_try_resolve_active_input_goal`/
  `_on_request_user_input_goal`/`_on_request_user_input_execute`/
  `_on_update_user_input_panel` (goal/feedback/result/update handling) --
  note this file only **relays** `panel_json`, it does not build panel
  content (§6.2).
- `rammp-orchestrator/rammp_orchestrator/rammp_orchestrator/ros/orchestrator_node.py`:
  `_build_idle_panel()`/`_build_selected_panel()` (idle/selection panel
  builders), `_browse_on_button()` (button-press dispatch), the
  `UiBridgeBrowseSession` usage around `_browse_show_idle`/
  `_browse_on_object_tapped`.
- `rammp-orchestrator/rammp_orchestrator/rammp_orchestrator/ros/engine_node.py`:
  `_progress_panel()` (live progress panel builder), `_publish_paced_progress`
  (pacing + button polling), the `UiBridgeProgressSession` usage around
  `_on_execute_action`.
- `rammp-interfaces-ros2/rammp_ui_bridge_interfaces/action/RequestUserInput.action`,
  `rammp-interfaces-ros2/rammp_ui_bridge_interfaces/srv/UpdateUserInputPanel.srv`
  -- the wire fields this document describes.
- `rammp-orchestrator/rammp_orchestrator/rammp_orchestrator/mocks/engines/pick_place_ui_demo.py`
  -- the mock engine §7.8-7.11's example is drawn from (its `_DEMO_CANDIDATES`
  and `pick` script).
- `rammp-UI-bridge/docs/NODE_INTERFACE.md` §5.2.C/§3.3.2 -- original design
  rationale (superset of the four legacy `UpdateSelection`/`UpdateProgress`/
  `UpdateActionResult`/`UpdateBridgeError` functions) and the "Open/TBD"
  list this document resolves.
- `rammp-UI-bridge/docs/ENGINE_UI_INTEGRATION_GUIDE.md` §4 -- shorter
  engine-facing summary; keep that one in sync if this schema changes.
