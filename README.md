# rammp-UI-bridge

A ROS2 node that bridges an **Unreal Engine (UE)** touchscreen UI to the
[RAMMP Orchestrator](https://github.com/rammp-org/rammp-orchestrator)'s
public ROS2 interface
([`rammp_orchestrator_interfaces`](https://github.com/rammp-org/rammp-interfaces-ros2)).
UE is not a ROS2 participant, so this node is the only thing that talks to
both sides: it translates UE user-input events into Orchestrator
service/action calls, and pushes Orchestrator state (detected objects,
action progress/results) back to UE for rendering.

```
 ┌──────────────┐   UE Remote Control    ┌────────────────┐   ROS2 services/   ┌───────────────┐
 │ Unreal Engine │ ───── WebSocket ─────▶│  rammp_ui_bridge│ ───── actions ────▶│ rammp_orchestr-│
 │ touchscreen UI│◀────── (JSON) ────────│      node       │◀── (topics/srv) ───│ ator           │
 └──────────────┘                        └────────────────┘                    └───────────────┘
```

## Prerequisites

Besides the usual ROS2 (Humble) + `rammp_orchestrator_interfaces`/
`rammp_ui_bridge_interfaces` colcon workspace setup, this node depends on
[`ramms-tools`](https://github.com/rammp-org/ramms-tools) (MIT licensed)
for its RMSS camera-streaming client, which is not on PyPI/rosdep -- install
it manually into the same Python environment colcon builds against. Pin the
same release tag `setup.py` declares (currently `v0.5.0`, the first with
the `MESH_BLOCKS` that `map_stream_node` needs; every tag from `v0.2.1` on
has [ramms-tools#13](https://github.com/rammp-org/ramms-tools/issues/13)'s
NumPy/setuptools fixes, so installing it doesn't upgrade the host's NumPy
and break the system `python3-scipy` ROS code elsewhere depends on):

```bash
pip install git+https://github.com/rammp-org/ramms-tools.git@v0.5.0
```

## Testing without real UE

`mock_ue` is a standalone dev tool that stands in for Unreal Engine itself
(not part of `ui_bridge_node` -- it never touches ROS2). It opens a
WebSocket *server* on `ue_host`/`ue_ws_port`'s default (`127.0.0.1:30020`)
and serves a small control web page:

```bash
ros2 run rammp_ui_bridge mock_ue
# then open http://127.0.0.1:8000/ in a browser
```

The page shows the live `panel_json` (title/message/buttons, clickable) and
detected objects (clickable -> `select_object`) `ui_bridge_node` is pushing,
and a connection-status/log panel. No `ue_host`/`ue_ws_port` parameter
changes are needed on `ui_bridge_node` since the defaults already match.
Video streaming (the separate RMSS TCP channel) is out of scope for this
mock -- it only covers the Remote Control WebSocket (panel/object push +
user-input) protocol. See
`rammp_ui_bridge/mocks/mock_ue.py`'s module docstring for the protocol
details.

## What this node does

1. **Connects to UE** over its Remote Control WebSocket API (a preset-based
   RPC + property-change-notification protocol UE exposes natively), and
   registers the configured preset on connect/reconnect.
2. **Translates UE user input into Orchestrator calls.** UE only ever
   reports that the user tapped an object or a button (`select_object` /
   `button_press` -- it has no notion of what a button *means*); the bridge
   maps the reported `button_id` back to the right Orchestrator call
   (`deselect`, `control` pause/resume/cancel, or `execute_action`) using a
   mapping it builds whenever it pushes a panel. When an engine is directly
   blocked waiting on user input (via the `~/request_user_input` action,
   below), the bridge checks that pending request first before falling back
   to its own Orchestrator-driven dispatch.
3. **Pushes state back to UE over four channels**: a camera video stream
   (RGBD from Perception and/or RGB from an engine's own camera, each
   optionally carrying detected-object info), system status (arm
   joints/base status), detected-objects pushes, and a single
   dynamic `InteractionPanel` JSON schema (title/message/buttons/progress)
   that lets UE build whatever popup/dialog the current task calls for
   without hardcoding layouts per action. See `docs/NODE_INTERFACE.md` §5.2
   for the full schema.
4. **Reports bridge health.** Publishes a connection-status topic so other
   ROS2 nodes/operators can see whether a UE instance is currently attached.
5. **Serves engines directly.** Exposes a `~/request_user_input` action
   (`rammp_ui_bridge_interfaces/RequestUserInput`) so an engine that needs
   user input mid-task (an overlay selection, a panel of buttons, or both)
   can ask the bridge directly, without going through the Orchestrator.

This node is intentionally "dumb": it owns no business logic of its own
(no capability/engine knowledge, no world-state rules) -- all of that lives
in the Orchestrator. The bridge only (de)serializes JSON across two
transports, mirroring how `rammp_orchestrator`'s own `ros/orchestrator_node`
is a thin transport layer over its framework-agnostic core.

See [`docs/NODE_INTERFACE.md`](docs/NODE_INTERFACE.md) for the full,
language-agnostic interface specification (ROS2 parameters/services/
actions/topics consumed or published, and the UE↔bridge JSON protocol), and
[`docs/LANGUAGE_DECISION.md`](docs/LANGUAGE_DECISION.md) for the
Python-vs-C++ implementation-language discussion.

**Writing a new engine?** See
[`docs/ENGINE_UI_INTEGRATION_GUIDE.md`](docs/ENGINE_UI_INTEGRATION_GUIDE.md)
for how to let the user pick which action to run (the Orchestrator's job)
versus how your engine asks the bridge directly, mid-action, for a target/
parameter choice (`RequestUserInput`, bypassing the Orchestrator).

## The map: `map_stream_node`

A second executable in the same package sends the robot's 3D map to the UI.
nvblox runs in its own container and publishes the mesh it builds
(`/nvblox_node/mesh`, `nvblox_msgs/msg/Mesh`) as changes. `map_stream_node`
keeps the whole map and sends it to UE's RMSS streaming server as
`MESH_BLOCKS` messages on channel 200. RammpUI's `ARammsMapMesh` draws them.
The node sends:

- the whole map, with `clear`, whenever it connects or reconnects to UE;
- after that, twice a second (`send_rate_hz`), each block that changed
  since the last send, once, however often it changed;
- the robot's pose in the map (TF from the mesh's frame to `base_frame`) on
  the same channel, so the UI, whose world is the robot's, can place the map
  around it.

Map data is never dropped. The node has its own synchronous connection, and a
failed send means a full resend on reconnect. The format is documented in
RammsStreaming's README ("Mesh blocks"), and `ramms_tools.streaming.meshblocks`
is the encoder this node uses. `ramms-map send` (ramms-tools) sends a saved
mesh the same way without ROS, for working on the UI.

```bash
ros2 launch rammp_ui_bridge map_stream.launch.py            # defaults: /nvblox_node/mesh to 127.0.0.1:30030
```

`rammp-alternative.map-stream.yaml` is its sheppy fragment. The image builds
`nvblox_msgs` from isaac_ros_nvblox (release 3.2), since rammp-base does not
carry it.

## Status

The `rammp_ui_bridge` ament_python package in this repo is the current,
maintained implementation, matching the interface spec below: Orchestrator
world-state/detected-objects polling and push, the unified
`InteractionPanel` scheme (built from a single `UpdatePanel` Remote Control
call), the two-command UE→bridge dispatch (`select_object`/`button_press`
with stale-ID error reporting), the token-gated `~/request_user_input`
action server + `~/request_user_input/update` service for direct
engine↔bridge interaction (§3.3.2 -- an object tap is reported to the
engine as feedback rather than completing the goal, so the engine can
react to repeated/alternating taps via `UpdateUserInputPanel` before the
user finally presses a button), and the camera base-layer stream
(§5.2.A) -- subscribes to the scene camera's raw color/depth topics
(§3.2) and forwards every frame to UE over the RMSS streaming protocol
from the [`ramms-tools`](https://github.com/rammp-org/ramms-tools)
dependency (`ramms_tools.streaming.StreamSender`, see "Prerequisites"
above), as well as the camera *overlay* layer (§3.3.1/§5.2.A) --
subscribes to a single shared topic (`engine_overlay_topic`, default
`/engine_overlay/image_raw`, `rammp_ui_bridge_interfaces/EngineOverlayImage`)
every engine publishes its own camera to (not per-engine, since only one
engine can hold execution resources at a time), and forwards those
frames to UE the same way on a separate channel/`stream_id` -- but only
once the frame's token is verified against the bridge's own
`~/ui_control/{acquire_control,release_control,status}` arbitration
endpoints (reusing `rammp_common_interfaces`' AcquireControl/
ReleaseControl/ControlStatus protocol -- the same grant also gates
`~/request_user_input`, since both represent the one currently-active
engine's exclusive right to talk to the UI), so a stale/crashed publisher
can't leak frames to UE. The overlay's visibility in UE is a separate,
token-gated trigger -- `~/engine_overlay/set_visible`
(`SetEngineOverlayVisible.srv`) -- that calls UE's own parameterless
`Open Camera Feed`/`Close Camera Feed` Remote Control function regardless
of whether frames are flowing; the Orchestrator calls it with
`visible=False` automatically once every `execute_action` finishes (see
`rammp-orchestrator`'s `docs/RUNTIME_FLOWS.md` §5), and an engine may call
it itself (via `ctx.set_overlay_visible()` in
`rammp-kitchen-capability-engines`) to show/hide it at some other specific
moment -- live-verified end to end via `mock_ue`. `rammp_orchestrator`'s `fridge_ui_demo` reference
engine now exercises `acquire_control`/`~/request_user_input`/
`~/request_user_input/update` live (holding `ui_control` for its whole
pausable/cancellable open/close run via its `UiBridgeProgressSession`
helper -- see `docs/ENGINE_UI_INTEGRATION_GUIDE.md` §2.1), verified
end to end via `mock_ue`; the camera-overlay path specifically is still
only exercised with synthetic test traffic, since no mock engine
publishes a real overlay camera yet. The
system-status channel (§5.2.B) now covers arm joints -- subscribes to
`arm_joint_states_topic` (default `/joint_states`,
`sensor_msgs/msg/JointState`, published by the arm driver or its sheppy
mock `arm_mock`) and forwards every joint through to UE **by name**
(not a hardcoded skeleton-bone index array like the Gen1 prototype),
radians converted to degrees, via a `UpdateArmJointStates` Remote
Control call -- but chair/base speed and status, the rest of §5.2.B,
is still not implementable: a mock base driver now exists
(`rammp_orchestrator/ros/mock_base_driver_node.py`), but it only
consumes `TwistSetpoint` for resource arbitration and publishes no
speed/odometry/status telemetry (see "Not yet in scope" in
`docs/NODE_INTERFACE.md`).

The C++ `camera_stream_node` (`rammp_ui_bridge_streaming`, the forwarder the
robot runs) also forwards the chair's six GMSL fisheyes
(`fisheye_front_left` ... `fisheye_rear_right`) for RammsUI to project:
each camera's `/<name>/image_raw/compressed` JPEG is sent as it is (RammsUI's
stream sink decodes it; `fisheye_send_compressed:=false` decodes it to BGRA8
here instead, for a RammsUI without that) as `camera/<name>/color` on
channel 10, 11, ...,
with its `CameraInfo`'s intrinsics *and lens* (`distortion_model:
"equidistant"` and `d`, which RammsUI projects through) and its pose from TF
(the image's optical `frame_id` in `tf_base_frame`). At most
`fisheye_max_fps` (10) frames a second each;
`forward_fisheye_cameras:=false` turns it off. See
`docs/NODE_INTERFACE.md` §5.2.A, "Fisheye layer".

It forwards the wrist camera's RGB-D too, the same way as the scene camera's:
`/wrist_camera/color/image_raw` and `/wrist_camera/depth/image_rect_raw`
(with their `CameraInfo`s' intrinsics) as `camera/wrist/color` and
`camera/wrist/depth` in group `camera/wrist`, on channels 3 and 4, so
RammsUI shows both cameras in 3D at once. The wrist camera moves with the
arm, so its pose (of each image's own frame, in `tf_base_frame`) is looked up
at the frame's own stamp. `forward_wrist_camera:=false` turns it off. See
`docs/NODE_INTERFACE.md` §5.2.A, "Wrist camera layer".

An earlier Python prototype that predates this package (built against an
outdated draft of `docs/NODE_INTERFACE.md`, before the `InteractionPanel`
redesign) lived in a local, uncommitted workspace folder
(`rammp-ui-bridge-local`); its Orchestrator-client wiring and UE WebSocket
transport were ported forward into this package, and it is now superseded.

## Relationship to the Gen1 prototype GUI bridge and ramms-tools

An earlier, hardware-specific GUI bridge (`rammp_prototype_gui.Gui_bridge`)
existed for the Gen1 chair+arm prototype. It streamed camera
color/depth/segmentation-mask frames to UE and mapped real robot joint
states into a UE skeleton, using the same RMSS binary streaming protocol
that [rammp-org/ramms-tools](https://github.com/rammp-org/ramms-tools)
packages as a reusable client SDK (`ramms_tools.streaming`). This bridge
depends on that same SDK (see "Prerequisites" above) for the camera base
layer -- see `docs/NODE_INTERFACE.md` §5.2.A -- now wired up to the scene
camera's real topics (§3.2). The joint/base-state side (§5.2.B) still has
no ROS2-side source -- see `docs/NODE_INTERFACE.md`'s "Not yet in scope"
section for what's blocked on that.

## Deployment: this image as sheppy alternatives

`Dockerfile` builds both `rammp_ui_bridge` and `rammp_ui_bridge_streaming`
into one image, `FROM ghcr.io/rammp-org/rammp-base:2.4.0-jp6` (interfaces
v2.3.0; any `rammp-base` from 2.2.0-jp6 on is compiled against
`rammp-interfaces-ros2` v2.1.0+, which is when
`SetEngineOverlayVisible`/`UpdateUserInputPanel` were added to
`rammp_ui_bridge_interfaces` -- earlier base tags carry an older, incompatible
copy of that package). CI (`.github/workflows/ci.yml`) validates,
builds, tests, smoke-tests, and publishes it to
`ghcr.io/rammp-org/rammp-ui-bridge` on every push to `main`.

This repo ships one real/mock fragment pair for `ui_bridge_node`, plus
`rammp-alternative.map-stream.yaml` for `map_stream_node` (above), transcribed into
`rammp-deployments`'s sheppy manifest the same way every
`rammp-kitchen-capability-engines` capability's own fragment is:

- `rammp-alternative.yaml` -- the real `ui_bridge_node`, expecting a real UE
  instance (or `mock_ue`, for local dev) reachable at `ue_host`/`ue_ws_port`.
- `rammp-alternative.mock.yaml` -- the exact same node/image/interface (this
  node has no internal simulation mode, unlike a capability engine's
  `mock:=true`), for an all-mock sheppy profile pointed at a `mock_ue`
  peer instead -- see that file's own comment and "Testing without real UE"
  above for `mock_ue` itself.

`scripts/validate_fragment.py` checks each fragment's shape (copied from
`rammp-kitchen-capability-engines`/`rammp-orchestrator`'s identical generic
checker -- keep all three in sync if any changes). `scripts/check_fragments.py`
additionally checks: both fragments' `id`s are unique, both pin this repo's
own GHCR image, the mock's `publishes`/`subscribes` match the real one
exactly, and the Dockerfile's `FROM` is pinned to a release/nightly tag.
`scripts/smoke.py` runs the built image the way `sheppyd` will (one real run
per fragment, its `params:` as a params file) and checks it stays up and
exits cleanly on `SIGTERM`.


