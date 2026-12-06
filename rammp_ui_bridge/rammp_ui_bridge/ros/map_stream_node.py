"""map_stream_node: sends nvblox's mesh, and the robot's pose in it, to the UI over RMSS.

nvblox (its own container) publishes the mesh it builds as ``nvblox_msgs/msg/Mesh`` changes. This node
keeps the whole map (``MapMirror``) and sends it to UE's RMSS streaming server as MESH_BLOCKS messages on
the map channel (200), twice a second by default:

* on connecting (and reconnecting): the whole map, with ``clear``;
* after that: the blocks changed since the last send, each once however often it changed.

Map data is never dropped. The sender is synchronous and the node's own: a send that fails disconnects it,
and the next connect sends the whole map again. A message is at most ``max_message_kb``. Connecting and
sending run on a thread of their own (a callback group of their own on a multi-threaded executor), so a slow
or unreachable UE never holds up reading the mesh: nvblox sends changes only, and one missed is lost. A
message that takes longer than ``ue_send_timeout`` seconds to send (all of it: a message is at most
``max_message_kb``, 256 KiB by default, so 5 s is a link below about 50 KiB/s) drops the connection.

It also sends the robot's pose in the map's frame (TF mesh frame -> ``base_frame``) as a pose message on
the same channel, so the UI, whose world is the robot's, can place the map around it.

Parameters (all have defaults that match the kitchen setup):

* ``mesh_topic`` (``/nvblox_node/mesh``)
* ``ue_host`` (``127.0.0.1``), ``ue_stream_port`` (30030), ``ue_stream_reconnect_period`` (3 s),
  ``ue_send_timeout`` (5 s)
* ``map_channel`` (200), ``map_layer`` (``mesh``)
* ``map_frame`` (empty: any): the frame the mesh is expected in. The map goes in the mesh's own
  ``header.frame_id`` whatever this says (its vertices are in that frame); a mesh in another frame is
  reported. ``base_frame`` (``base_link``)
* ``voxel_size`` (0: the block size / 8, as nvblox's blocks are 8 voxels a side)
* ``send_rate_hz`` (2), ``pose_rate_hz`` (15), ``max_message_kb`` (256)
"""

from __future__ import annotations

import logging
import struct
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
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
        self._send_timeout = float(p("ue_send_timeout", 5.0).value)
        self._channel = int(p("map_channel", DEFAULT_CHANNEL).value)
        self._layer = p("map_layer", "mesh").value
        self._map_frame_param = p("map_frame", "").value
        self._base_frame = p("base_frame", "base_link").value
        self._voxel_size = float(p("voxel_size", 0.0).value)
        send_rate = float(p("send_rate_hz", 2.0).value)
        pose_rate = float(p("pose_rate_hz", 15.0).value)
        self._max_bytes = int(p("max_message_kb", 256).value) * 1024

        self._mirror = MapMirror()
        # The mesh callback and the UE side run on different threads: the mirror is shared under this lock,
        # held only to change it or take from it, never while encoding or sending.
        self._mirror_lock = threading.Lock()
        self._frame_warned = ""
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
        # Reading the mesh, sending the map and sending the pose each in a group of their own, so a send that
        # blocks never holds up the mesh, and the pose keeps its rate while a large map goes out. The two
        # senders share the sender, which writes each message whole (its send lock): a pose may go between
        # two parts of the map, never inside one.
        self.create_subscription(Mesh, self._mesh_topic, self._on_mesh, qos, raw=True,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self._conn_lock = threading.Lock()  # connecting and dropping the connection
        self._closing = False
        # Bumped on every connect: a send's failure drops the connection it was sent on, never a newer one.
        self._conn_gen = 0
        ue_side = MutuallyExclusiveCallbackGroup()
        self.create_timer(1.0 / max(send_rate, 0.1), self._send_map, callback_group=ue_side)
        self.create_timer(30.0, self._log_stats, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / max(pose_rate, 0.1), self._send_pose, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            f"map from {self._mesh_topic} to UE at {self._host}:{self._port}, channel {self._channel}, "
            f"layer '{self._layer}'")

    # -- ROS side ----------------------------------------------------------------------------------

    @property
    def _map_frame(self) -> str:
        """The frame the map goes in: the mesh's own, since its vertices are in it."""
        return self._mirror.frame

    def _on_mesh(self, data: bytes) -> None:
        t0 = time.monotonic()
        try:
            msg = parse_mesh_cdr(data)
        except (ValueError, struct.error) as exc:
            self.get_logger().error(f"a mesh message could not be read ({exc}); skipped")
            return
        with self._mirror_lock:
            self._mirror.apply(msg.blocks, msg.block_size, clear=msg.clear, frame=msg.frame_id)
        self._parse_s += time.monotonic() - t0
        if self._map_frame_param and msg.frame_id != self._map_frame_param and self._frame_warned != msg.frame_id:
            self._frame_warned = msg.frame_id
            self.get_logger().warning(
                f"the mesh is in '{msg.frame_id}', not map_frame '{self._map_frame_param}': the map and the "
                f"pose go in '{msg.frame_id}'")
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
        if self._closing:
            return False
        if self._sender.is_connected():
            return True
        now = time.monotonic()
        if now < self._next_connect:
            return False
        self._next_connect = now + self._reconnect_period
        try:
            with self._conn_lock:
                if self._closing:
                    return False
                self._sender.connect(send_timeout=self._send_timeout if self._send_timeout > 0 else None)
                if self._closing:
                    # close() came while this connected, saw no connection, and left: undo it here.
                    self._sender.disconnect()
                    return False
                self._conn_gen += 1
                self._resync = True
        except OSError as exc:
            self._connect_failures += 1
            if self._connect_failures == 1 or self._connect_failures % 10 == 0:
                self.get_logger().warning(
                    f"UE streaming server connect failed (attempt #{self._connect_failures}) "
                    f"to {self._host}:{self._port}: {exc!r}")
            return False
        self._connect_failures = 0
        self._last_pose = None
        return True

    def _send(self, blocks, clear: bool, block_size: float, frame: str) -> int:
        voxel = self._voxel_size or (block_size / 8.0)
        t0 = time.monotonic()
        parts = self._sender.send_mesh_blocks(
            self._channel, blocks, block_size, frame=frame or "odom",
            voxel_size=voxel, epoch=self._epoch, clear=clear, layer=self._layer, source="nvblox",
            max_bytes=self._max_bytes)
        self._send_s += time.monotonic() - t0
        self._sent_messages += parts
        return parts

    def _drop_connection(self, exc: Exception, gen: int) -> None:
        with self._conn_lock:
            self._drop_locked(exc, gen)

    def _drop_locked(self, exc: Exception, gen: int) -> None:
        """Drop connection ``gen`` (under ``_conn_lock``) if it is still the current one."""
        if gen != self._conn_gen or not self._sender.is_connected():
            return  # the other sender saw it first, and perhaps a new connection is up already
        self._resync = True
        self.get_logger().warning(f"UE streaming connection lost ({exc!r}); the whole map goes again on reconnect")
        try:
            self._sender.disconnect()
        except Exception:  # noqa: BLE001 -- already broken
            pass

    def _send_map(self) -> None:
        if self._mirror.block_size <= 0.0 or not self._connected():
            return
        gen = self._conn_gen
        # Take what to send under the lock, then encode and send without it. Blocks are replaced in the
        # mirror, never changed in place, so what was taken stays as it was.
        with self._mirror_lock:
            block_size, frame = self._mirror.block_size, self._mirror.frame
            if self._resync:
                whole, cleared, blocks = True, True, self._mirror.take_all()
            elif self._mirror.pending:
                whole = False
                cleared, blocks = self._mirror.take_changes()
            else:
                return
        try:
            t0 = time.monotonic()
            parts = self._send(blocks, clear=cleared, block_size=block_size, frame=frame)
            self._sent_blocks += len(blocks)
            if whole:
                with self._conn_lock:
                    if gen == self._conn_gen:
                        self._resync = False
                self.get_logger().info(
                    f"sent the whole map: {len(blocks)} blocks in {parts} message(s), {time.monotonic() - t0:.2f} s")
        except (OSError, RuntimeError) as exc:
            # What was taken is lost to the UE side, but not to the map: the reconnect sends it all again.
            self._drop_connection(exc, gen)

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
        # Under the connection lock, so the pose goes on the connection it checked and a failure drops that one:
        # the map side reconnects only under the lock. A pose is small; close() does not take the lock, so it
        # can still end a pose send blocked on a stalled UE.
        with self._conn_lock:
            if self._closing or not self._sender.is_connected() or self._resync:
                return
            gen = self._conn_gen
            try:
                self._sender.send_pose(self._channel, pose[:3], pose[3:], frame=frame, child_frame=self._base_frame,
                                       layer=self._layer)
            except (OSError, RuntimeError) as exc:
                self._drop_locked(exc, gen)
                return
        self._last_pose = pose
        self._last_pose_sent = now

    def close(self) -> None:
        """Stop talking to UE: no more connects, and the connection closed, which also ends a send blocked on a
        stalled UE (the socket is shut down under it). Call before waiting for the executor's callbacks. Not
        under ``_conn_lock``: a pose send blocked on a stalled UE holds it."""
        self._closing = True
        if self._sender.is_connected():
            try:
                self._sender.disconnect()
            except Exception:  # noqa: BLE001 -- closing anyway
                pass

    def destroy_node(self) -> None:
        self.close()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MapStreamNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # The connection first: a callback blocked sending to a stalled UE ends with it, so the executor's
        # shutdown, which waits for its callbacks, does not wait forever.
        node.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
