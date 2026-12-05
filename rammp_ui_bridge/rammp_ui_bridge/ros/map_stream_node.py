"""map_stream_node: sends nvblox's mesh, and the robot's pose in it, to the UI over RMSS.

nvblox (its own container) publishes the mesh it builds as ``nvblox_msgs/msg/Mesh`` changes. This node
keeps the whole map (``MapMirror``) and sends it to UE's RMSS streaming server as MESH_BLOCKS messages on
the map channel (200), twice a second by default:

* on connecting (and reconnecting): the whole map, with ``clear``;
* after that: the blocks changed since the last send, each once however often it changed.

Map data is never dropped. The sender is synchronous and the node's own: a send that fails disconnects it,
and the next connect sends the whole map again. A message is at most ``max_message_kb``.

It also sends the robot's pose in the map's frame (TF ``map_frame`` -> ``base_frame``) as a pose message on
the same channel, so the UI, whose world is the robot's, can place the map around it.

Parameters (all have defaults that match the kitchen setup):

* ``mesh_topic`` (``/nvblox_node/mesh``)
* ``ue_host`` (``127.0.0.1``), ``ue_stream_port`` (30030), ``ue_stream_reconnect_period`` (3 s)
* ``map_channel`` (200), ``map_layer`` (``mesh``)
* ``map_frame`` (empty: the mesh's own ``header.frame_id``), ``base_frame`` (``base_link``)
* ``voxel_size`` (0: the block size / 8, as nvblox's blocks are 8 voxels a side)
* ``send_rate_hz`` (2), ``pose_rate_hz`` (15), ``max_message_kb`` (256)
"""

from __future__ import annotations

import logging
import struct
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.time import Time

import tf2_ros

from nvblox_msgs.msg import Mesh

from ramms_tools.streaming import StreamSender
from ramms_tools.streaming.meshblocks import DEFAULT_CHANNEL

from ..map_mirror import MapMirror, parse_mesh_cdr

_stream_logger = logging.getLogger("ramms_tools.streaming")
if not _stream_logger.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(asctime)s [%(name)s] %(levelname)s: %(message)s"))
    _stream_logger.addHandler(_handler)
    _stream_logger.propagate = False
    _stream_logger.setLevel(logging.INFO)


class MapStreamNode(Node):
    def __init__(self) -> None:
        super().__init__("map_stream_node")
        p = self.declare_parameter
        self._mesh_topic = p("mesh_topic", "/nvblox_node/mesh").value
        self._host = p("ue_host", "127.0.0.1").value
        self._port = int(p("ue_stream_port", 30030).value)
        self._reconnect_period = float(p("ue_stream_reconnect_period", 3.0).value)
        self._channel = int(p("map_channel", DEFAULT_CHANNEL).value)
        self._layer = p("map_layer", "mesh").value
        self._map_frame_param = p("map_frame", "").value
        self._base_frame = p("base_frame", "base_link").value
        self._voxel_size = float(p("voxel_size", 0.0).value)
        send_rate = float(p("send_rate_hz", 2.0).value)
        pose_rate = float(p("pose_rate_hz", 15.0).value)
        self._max_bytes = int(p("max_message_kb", 256).value) * 1024

        self._mirror = MapMirror()
        # A new epoch per run: the UI clears what an earlier run of this node sent it.
        self._epoch = int(time.time()) & 0x7FFFFFFF
        # Synchronous (no queue): a send returns once its bytes are in the socket, and nothing is ever dropped.
        self._sender = StreamSender(self._host, self._port, queue_size=0)
        self._resync = True  # the next send is the whole map, with clear
        self._next_connect = 0.0
        self._connect_failures = 0
        self._last_pose: tuple | None = None
        self._last_pose_sent = 0.0
        self._messages = 0
        self._parse_s = 0.0
        self._sent_blocks = 0
        self._sent_messages = 0
        self._send_s = 0.0

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # nvblox publishes changes only, and keeps only its latest message (reliable, depth 1): a subscriber
        # that falls behind loses changes. So the mesh is read raw, straight from its bytes (parse_mesh_cdr),
        # never turned into rclpy's Python objects, which for a large mesh takes seconds.
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=20)
        self.create_subscription(Mesh, self._mesh_topic, self._on_mesh, qos, raw=True)
        self.create_timer(1.0 / max(send_rate, 0.1), self._send_map)
        self.create_timer(1.0 / max(pose_rate, 0.1), self._send_pose)
        self.create_timer(30.0, self._log_stats)
        self.get_logger().info(
            f"map from {self._mesh_topic} to UE at {self._host}:{self._port}, channel {self._channel}, "
            f"layer '{self._layer}'")

    # -- ROS side ----------------------------------------------------------------------------------

    @property
    def _map_frame(self) -> str:
        return self._map_frame_param or self._mirror.frame

    def _on_mesh(self, data: bytes) -> None:
        t0 = time.monotonic()
        try:
            msg = parse_mesh_cdr(data)
        except (ValueError, struct.error) as exc:
            self.get_logger().error(f"a mesh message could not be read ({exc}); skipped")
            return
        self._mirror.apply(msg.blocks, msg.block_size, clear=msg.clear, frame=msg.frame_id)
        self._parse_s += time.monotonic() - t0
        self._messages += 1
        if self._messages == 1:
            self.get_logger().info(
                f"first mesh: {len(msg.blocks)} blocks of {msg.block_size:.2f} m in '{msg.frame_id}'")

    def _log_stats(self) -> None:
        if not self._messages:
            return
        self.get_logger().info(
            f"{self._messages} mesh messages read ({1000.0 * self._parse_s / self._messages:.1f} ms each), "
            f"map {len(self._mirror.blocks)} blocks; sent {self._sent_blocks} blocks in {self._sent_messages} "
            f"messages ({self._send_s:.1f} s sending); "
            f"UE {'connected' if self._sender.is_connected() else 'not connected'}")

    # -- UE side -----------------------------------------------------------------------------------

    def _connected(self) -> bool:
        if self._sender.is_connected():
            return True
        now = time.monotonic()
        if now < self._next_connect:
            return False
        self._next_connect = now + self._reconnect_period
        try:
            self._sender.connect()
        except OSError as exc:
            self._connect_failures += 1
            if self._connect_failures == 1 or self._connect_failures % 10 == 0:
                self.get_logger().warning(
                    f"UE streaming server connect failed (attempt #{self._connect_failures}) "
                    f"to {self._host}:{self._port}: {exc!r}")
            return False
        self._connect_failures = 0
        self._resync = True
        self._last_pose = None
        return True

    def _send(self, blocks, clear: bool) -> int:
        voxel = self._voxel_size or (self._mirror.block_size / 8.0)
        t0 = time.monotonic()
        parts = self._sender.send_mesh_blocks(
            self._channel, blocks, self._mirror.block_size, frame=self._mirror.frame or "odom",
            voxel_size=voxel, epoch=self._epoch, clear=clear, layer=self._layer, source="nvblox",
            max_bytes=self._max_bytes)
        self._send_s += time.monotonic() - t0
        self._sent_messages += parts
        return parts

    def _drop_connection(self, exc: Exception) -> None:
        self.get_logger().warning(f"UE streaming connection lost ({exc!r}); the whole map goes again on reconnect")
        try:
            self._sender.disconnect()
        except Exception:  # noqa: BLE001 -- already broken
            pass
        self._resync = True

    def _send_map(self) -> None:
        if self._mirror.block_size <= 0.0 or not self._connected():
            return
        try:
            if self._resync:
                blocks = self._mirror.take_all()
                t0 = time.monotonic()
                parts = self._send(blocks, clear=True)
                self._resync = False
                self._sent_blocks += len(blocks)
                self.get_logger().info(
                    f"sent the whole map: {len(blocks)} blocks in {parts} message(s), {time.monotonic() - t0:.2f} s")
            elif self._mirror.pending:
                cleared, blocks = self._mirror.take_changes()
                self._send(blocks, clear=cleared)
                self._sent_blocks += len(blocks)
        except (OSError, RuntimeError) as exc:
            self._drop_connection(exc)

    def _send_pose(self) -> None:
        frame = self._map_frame
        if not frame or not self._sender.is_connected() or self._resync:
            return
        try:
            tf = self._tf_buffer.lookup_transform(frame, self._base_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return
        t, q = tf.transform.translation, tf.transform.rotation
        pose = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        now = time.monotonic()
        # Unchanged: once a second, so a UI that restarted between two sends still gets one.
        if pose == self._last_pose and now - self._last_pose_sent < 1.0:
            return
        try:
            self._sender.send_pose(self._channel, pose[:3], pose[3:], frame=frame, child_frame=self._base_frame,
                                   layer=self._layer)
        except (OSError, RuntimeError) as exc:
            self._drop_connection(exc)
            return
        self._last_pose = pose
        self._last_pose_sent = now

    def destroy_node(self) -> None:
        if self._sender.is_connected():
            self._sender.disconnect()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MapStreamNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
