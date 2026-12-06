# syntax=docker/dockerfile:1

# Container image for the rammp_ui_bridge node (+ its C++
# rammp_ui_bridge_streaming sibling package).
#
# Copied from RAMMP-docker's templates/module.Dockerfile (see that repo for
# the generic, heavily-commented version this is based on) and
# rammp-orchestrator's Dockerfile (same base-image/overlay pattern).
#
# The base image already contains ROS 2 Humble, Cyclone DDS, and the RAMMP
# interface contract (including rammp_ui_bridge_interfaces and
# rammp_orchestrator_interfaces), so this copies ONLY this repo.

# ── Pick and pin the base ────────────────────────────────────────────────────
# rammp-base, not rammp-cuda: the bridge has no GPU workload -- it only
# relays UE WebSocket/RMSS traffic and ROS2 topics/services. Pin an explicit
# VERSION, not the floating :humble tag, so this image records exactly which
# robot-interface version it was built against.
#
# This image is arm64/Jetson only -- build it on the Jetson, or on a native
# arm64 CI runner.
#
# 2.0.0-jp6 carries rammp_ui_bridge_interfaces, but only as of the
# rammp-interfaces-ros2 contract it compiled in at the time (v2.0.0), which
# predates the UI-control services this node actually calls
# (SetEngineOverlayVisible/UpdateUserInputPanel were added in interfaces
# v2.1.0). 2.2.0-jp6 is the first rammp-base release built against
# rammp-interfaces-ros2 v2.1.0+, the earliest base tag that actually has
# everything this bridge needs. 2.4.0-jp6 carries v2.3.0 (matches
# rammp-orchestrator's own pin).
FROM ghcr.io/rammp-org/rammp-base:2.4.0-jp6

# Unbuffer Python's stdout: without this, print()-based logs (e.g. "GUI
# connected."/"GUI disconnected." in unreal_remote_websocket) are fully
# block-buffered under Docker (stdout isn't a tty), so they only reach
# `docker logs` whenever the buffer happens to fill or the process exits --
# confirmed live: "GUI connected." only appeared in the log at the same
# moment the node was killed, many minutes after the connection actually
# happened, making the log look like nothing had connected at all. The
# `logging` module's lines (written to stderr, which Python never
# block-buffers) were unaffected and always showed up immediately.
ENV PYTHONUNBUFFERED=1

# ── Build this repo's packages into their own overlay ───────────────────────
# /module_ws is a separate workspace layered on top of the base's /ros2_ws.
# The entrypoint sources it automatically. Building here rather than into
# /ros2_ws means this build does not recompile the robot interfaces (much
# faster) and cannot accidentally ship a modified copy of them.
WORKDIR /module_ws

COPY . /module_ws/src/rammp_ui_bridge/

# colcon finds every package.xml under src/, so both rammp_ui_bridge
# (ament_python) and rammp_ui_bridge_streaming (ament_cmake, C++) are built.
# The base ships rosdep's sources but no cache, so rosdep update first (bare
# rosdep install fails with "rosdep installation has not been initialized
# yet" otherwise). ramms-tools (rammp_ui_bridge/setup.py's pinned git
# dependency) has no rosdep key -- `colcon build`'s ament_python step does
# NOT pip-install a package's install_requires (confirmed the hard way: CI's
# first real build produced an image that couldn't import ramms_tools at
# all), so it needs its own explicit pip install, pinned to the exact same
# tag setup.py declares (per package.xml's own comment on this). Plain
# `pip install git+<url>@<tag>`, not the PEP 508 `name @ git+<url>` form --
# the latter also failed CI, since pip cross-checks the requested name
# ("ramms-tools") against this package's own build metadata name and
# rejects the install on any mismatch.
#
# Also upgrade setuptools/wheel first AND build with --no-build-isolation:
# ramms-tools has no setup.py/setup.cfg, only a pyproject.toml with PEP 621
# `[project]` metadata and `[tool.setuptools.packages.find]`. Ubuntu/Debian's
# python3-pip's "isolated" build environment for a pyproject.toml-only
# package does not fully isolate -- it still resolves the system
# `/usr/lib/python3/dist-packages/setuptools` (jammy's 59.6.0, which
# predates PEP 621 support) ahead of whatever newer setuptools pip installs
# into its own ephemeral build env, so metadata generation silently reads no
# name/version/packages at all. Confirmed the hard way twice: CI's build
# kept "succeeding" while silently producing a near-empty `UNKNOWN-0.0.0`
# wheel (1.8 KB, vs. the real ~119 KB package) even after upgrading
# setuptools system-wide, because that upgrade only helps once isolation is
# turned off and the (now-correct) real environment's setuptools is used
# directly instead of pip's broken ephemeral one.
# Keeps /module_ws/build (unlike rammp-orchestrator's Dockerfile, which
# removes it): rammp_ui_bridge_streaming's gtest binary isn't installed by
# `colcon build` (ament_add_gtest only places it under build/), and CI's own
# docker-build-then-test-inside-the-image step needs it there.
#
# Also upgrade websockets after rosdep install: rosdep resolves
# package.xml's `python3-websockets` exec_depend to Ubuntu jammy's apt
# package, pinned at 9.1-1 -- which predates Python 3.10 support. Its
# connection-teardown code (legacy/protocol.py) still calls
# `asyncio.Lock(loop=...)`/`Event(loop=...)` guarded by a `sys.version_info
# < (3, 8)` check that resolves to `loop=None` (not omitting the kwarg
# entirely) on 3.10+, and Python 3.10's asyncio locks reject even an
# explicit `loop=None` with `TypeError: As of 3.10, the *loop* parameter was
# removed...`. This only fires when a WS connection actually closes (e.g.
# UE's connection dropping, or this node being stopped) -- confirmed live:
# killing ui_bridge_node logged "GUI connection error: As of 3.10, the *loop*
# parameter was removed from Lock() since it is no longer necessary" and the
# UE connection never recovered. Upgrading to any websockets>=10 removes
# these guarded loop= call sites entirely; pip-installed packages live under
# /usr/local/lib and shadow rosdep's apt copy at /usr/lib on `sys.path`, so
# this is enough to fix it without touching the rosdep dependency itself
# (still a valid key, just a stale version).
#
# nvblox_msgs (map_stream_node subscribes to nvblox's nvblox_msgs/msg/Mesh) is
# not in rammp-base, and the whole of isaac_ros_nvblox is far more than this
# needs: only its nvblox_msgs package is checked out, at the release the
# nvblox container runs (Isaac ROS 3.2), and built here with the rest. Its
# package.xml names isaac_ros_common as a build_depend its CMakeLists never
# uses, which rosdep cannot resolve: skipped.
RUN . /opt/ros/humble/setup.sh \
    && . /ros2_ws/install/setup.sh \
    && apt-get update \
    && apt-get install -y --no-install-recommends git \
    && git clone --quiet --depth 1 --branch v3.2-9 --filter=blob:none --sparse \
         https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox.git /tmp/isaac_ros_nvblox \
    && git -C /tmp/isaac_ros_nvblox sparse-checkout set nvblox_msgs \
    && mv /tmp/isaac_ros_nvblox/nvblox_msgs src/nvblox_msgs \
    && rm -rf /tmp/isaac_ros_nvblox \
    && rosdep update --rosdistro humble \
    && rosdep install --from-paths src --ignore-src -y --skip-keys isaac_ros_common \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir --upgrade 'setuptools>=68,<80' wheel \
    && python3 -m pip install --no-cache-dir --no-build-isolation \
         'git+https://github.com/rammp-org/ramms-tools.git@70fa6860c377ff51d8486b3609132b9f4b54982a' \
    && python3 -m pip install --no-cache-dir --upgrade 'websockets>=12,<17' \
    && colcon build \
    && rm -rf /module_ws/log

# ros2 launch: what every engine developer actually runs today, per
# README.md/docs/MANUAL_TESTING.md, and the default when this image is run
# standalone (no sheppy). sheppy's own rammp-alternative.yaml overrides this
# CMD with the node's installed executable directly (ros2 launch rejects the
# --ros-args --params-file sheppy appends) -- the launch file's
# LaunchConfiguration names are the same as the node's own parameter names,
# so the same params work either way.
CMD ["ros2", "launch", "rammp_ui_bridge", "ui_bridge.launch.py"]

# `ros2 launch` on Humble has no SIGTERM handler: as PID 1 it ignores the
# SIGTERM `docker stop` (and `sheppy woof`) sends and is SIGKILLed after the
# grace period, leaving the node no chance to close its UE WebSocket/RMSS
# connections cleanly. On SIGINT it shuts its nodes down properly, so make
# that the stop signal (same fix already proven in
# rammp-kitchen-capability-engines's Dockerfiles).
STOPSIGNAL SIGINT

# ── Running on the robot ────────────────────────────────────────────────────
#   docker run --rm --network host --ipc host \
#     ghcr.io/rammp-org/rammp-ui-bridge:<version>
#
#   --network host    required for DDS discovery. On a bridge network Cyclone
#                     binds the bridge interface and nodes in other containers
#                     never discover each other.
#   --ipc host        lets Cyclone use shared memory between containers.
