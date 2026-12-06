"""The map the UI should have: every block of a mapper's mesh, and which blocks it has not been sent yet.

nvblox publishes its mesh as changes (the blocks that changed since the last message, an empty block for one
it removed, and ``clear`` when the whole map follows). The UI may connect, drop and reconnect at any time, so
the map streamer keeps the whole map here and sends the UI either everything (after a connect) or what changed
since the last send (``take_changes``): a block that changed five times between two sends is sent once.

Pure Python, no ROS. ``parse_mesh_cdr`` reads an ``nvblox_msgs/msg/Mesh`` straight from its serialized bytes (a
raw subscription), which is what keeps up with nvblox: turning a large mesh into rclpy's Python objects first
takes seconds on the Jetson, and nvblox's publisher keeps only the latest message, so a subscriber that falls
behind loses changes. ``mesh_blocks_from_msg`` takes anything shaped like the message, for tests and tools.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Iterable, Iterator, Optional

import numpy as np

from ramms_tools.streaming.meshblocks import MeshBlock

Index = tuple[int, int, int]


def mesh_block_from_arrays(index, vertices: np.ndarray, normals: Optional[np.ndarray], colors: Optional[np.ndarray],
                           triangles: np.ndarray) -> MeshBlock:
    """One nvblox mesh block as a :class:`MeshBlock`: ``vertices`` and ``normals`` (n, 3) metres and unit vectors,
    ``colors`` (n, 3 or 4) in 0..1, ``triangles`` a flat int list. No vertices: the block was removed."""
    key = (int(index[0]), int(index[1]), int(index[2]))
    n = len(vertices)
    if n == 0:
        return MeshBlock.removal(key)
    # Copies the block owns: a view into a raw message would keep the whole message alive for as long as the
    # map keeps this block.
    positions = np.array(vertices, np.float32, copy=True).reshape(n, 3)
    if normals is not None and len(normals) == n:
        normals = np.array(normals, np.float32, copy=True).reshape(n, 3)
    else:
        normals = None
    if colors is not None and len(colors) == n:
        rgb = np.clip(np.rint(np.asarray(colors, np.float32)[:, :3] * 255.0), 0, 255).astype(np.uint8)
    else:
        rgb = np.full((n, 3), 200, np.uint8)  # nvblox without colour: a light grey
    tris = np.asarray(triangles, np.int64)
    tris = tris[: len(tris) // 3 * 3].reshape(-1, 3)
    # Indices outside the block's own vertices would be refused by the UI: drop those triangles.
    tris = tris[(tris >= 0).all(axis=1) & (tris < n).all(axis=1)]
    return MeshBlock(key, positions, rgb, normals, tris.astype(np.uint16))


def mesh_block_from_msg(index, block) -> MeshBlock:
    """One ``nvblox_msgs/MeshBlock`` message object (Point32 vertices and normals, ColorRGBA colours, int32
    triangles) as a :class:`MeshBlock`."""
    n = len(block.vertices)
    return mesh_block_from_arrays(
        (index.x, index.y, index.z),
        np.array([(p.x, p.y, p.z) for p in block.vertices], np.float32).reshape(n, 3),
        np.array([(p.x, p.y, p.z) for p in block.normals], np.float32).reshape(-1, 3) if block.normals else None,
        np.array([(c.r, c.g, c.b) for c in block.colors], np.float32).reshape(-1, 3) if block.colors else None,
        list(block.triangles))


def mesh_blocks_from_msg(msg) -> Iterator[MeshBlock]:
    """Every block of an ``nvblox_msgs/msg/Mesh`` message object, removals included."""
    for index, block in zip(msg.block_indices, msg.blocks):
        yield mesh_block_from_msg(index, block)


@dataclass
class MeshMessage:
    """What ``parse_mesh_cdr`` reads from an ``nvblox_msgs/msg/Mesh``."""

    frame_id: str
    block_size: float
    clear: bool
    blocks: list[MeshBlock]


_U32 = struct.Struct("<I")
_F32 = struct.Struct("<f")


def parse_mesh_cdr(data: bytes) -> MeshMessage:
    """Read a serialized ``nvblox_msgs/msg/Mesh`` (little-endian CDR, as a raw subscription hands it over).

    The layout: 4 bytes of encapsulation; header (stamp: int32 sec, uint32 nanosec; frame_id: uint32 length
    including its NUL, then the characters); float32 block_size_m; block_indices (uint32 count, then int32 x, y,
    z each); blocks (uint32 count, then per block: vertices and normals as uint32 count + float32 x, y, z each,
    colors as uint32 count + float32 r, g, b, a each, triangles as uint32 count + int32 each); bool clear. Every
    field is 4-byte aligned except after the string, which is padded to 4.
    """
    buf = memoryview(data)
    if len(buf) < 4 or buf[1] != 1:
        raise ValueError("not little-endian CDR")
    o = 4 + 8  # encapsulation, stamp

    def count() -> int:
        nonlocal o
        o = (o + 3) & ~3
        (n,) = _U32.unpack_from(buf, o)
        o += 4
        return n

    def floats(n: int, width: int) -> np.ndarray:
        nonlocal o
        a = np.frombuffer(buf, "<f4", n * width, o).reshape(n, width)
        o += 4 * n * width
        return a

    length = count()
    frame_id = bytes(buf[o:o + max(length - 1, 0)]).decode("utf-8", "replace")
    o += length
    o = (o + 3) & ~3
    (block_size,) = _F32.unpack_from(buf, o)
    o += 4
    n = count()
    indices = np.frombuffer(buf, "<i4", n * 3, o).reshape(n, 3)
    o += 12 * n
    nb = count()
    if nb != n:
        raise ValueError(f"{n} block indices but {nb} blocks")
    blocks = []
    for i in range(nb):
        v = floats(count(), 3)
        nrm = floats(count(), 3)
        col = floats(count(), 4)
        nt = count()
        tri = np.frombuffer(buf, "<i4", nt, o)
        o += 4 * nt
        blocks.append(mesh_block_from_arrays(indices[i], v, nrm, col, tri))
    if o >= len(buf):
        raise ValueError("cut short before 'clear'")
    return MeshMessage(frame_id, float(block_size), bool(buf[o]), blocks)


@dataclass
class MapMirror:
    """The whole map, and the blocks changed since they were last taken."""

    block_size: float = 0.0
    frame: str = ""
    blocks: dict[Index, MeshBlock] = field(default_factory=dict)
    _changed: set[Index] = field(default_factory=set)
    _cleared: bool = False

    def apply(self, blocks: Iterable[MeshBlock], block_size: float, *, clear: bool = False, frame: str = "") -> None:
        """Apply one message's blocks. ``clear`` (or a new block size or frame) empties the map first."""
        if self.blocks and ((block_size and abs(block_size - self.block_size) > 1e-6) or (frame and frame != self.frame)):
            clear = True
        if clear:
            self.blocks.clear()
            self._changed.clear()
            self._cleared = True
        if block_size:
            self.block_size = block_size
        if frame:
            self.frame = frame
        for block in blocks:
            key = tuple(block.index)
            if block.removed:
                self.blocks.pop(key, None)
            else:
                self.blocks[key] = block
            self._changed.add(key)

    def take_changes(self) -> tuple[bool, list[MeshBlock]]:
        """Whether the map was cleared, and the blocks changed (a removal for each one gone), since the last
        take. Taking them marks them sent."""
        changes = [self.blocks.get(key) or MeshBlock.removal(key) for key in sorted(self._changed)]
        cleared = self._cleared
        self._changed.clear()
        self._cleared = False
        return cleared, changes

    def take_all(self) -> list[MeshBlock]:
        """Every block, for a receiver that has nothing (just connected). Marks everything sent."""
        self._changed.clear()
        self._cleared = False
        return [self.blocks[key] for key in sorted(self.blocks)]

    @property
    def pending(self) -> bool:
        return self._cleared or bool(self._changed)
