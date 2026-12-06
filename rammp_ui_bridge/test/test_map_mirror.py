"""MapMirror and the nvblox_msgs/Mesh conversion, with stand-ins for the ROS messages."""

import struct
from types import SimpleNamespace as NS

import numpy as np
import pytest

from ramms_tools.streaming import meshblocks as mb

from rammp_ui_bridge.map_mirror import MapMirror, mesh_block_from_msg, mesh_blocks_from_msg, parse_mesh_cdr


def _point(x, y, z):
    return NS(x=x, y=y, z=z)


def _block(n=3, colors=True, normals=True, triangles=(0, 1, 2)):
    return NS(
        vertices=[_point(0.1 * i, 0.05, 0.02) for i in range(n)],
        normals=[_point(0.0, 0.0, 1.0) for _ in range(n)] if normals else [],
        colors=[NS(r=1.0, g=0.5, b=0.0, a=1.0) for _ in range(n)] if colors else [],
        triangles=list(triangles),
    )


def _mesh(entries, block_size=0.4, clear=False, frame="odom"):
    return NS(header=NS(frame_id=frame), block_size_m=block_size, clear=clear,
              block_indices=[NS(x=i[0], y=i[1], z=i[2]) for i, _ in entries], blocks=[b for _, b in entries])


def test_a_block_converts():
    b = mesh_block_from_msg(NS(x=1, y=-2, z=0), _block())
    assert b.index == (1, -2, 0)
    np.testing.assert_allclose(b.positions[2], [0.2, 0.05, 0.02], atol=1e-6)
    assert b.colors.dtype == np.uint8 and b.colors[0].tolist() == [255, 128, 0]
    np.testing.assert_allclose(b.normals[0], [0, 0, 1])
    assert b.triangles.tolist() == [[0, 1, 2]]
    # It packs as the UI expects.
    assert len(mb.pack_block(b, 0.4)) == mb.packed_size(3, 1)


def test_an_empty_block_is_a_removal():
    assert mesh_block_from_msg(NS(x=0, y=0, z=0), _block(n=0, triangles=())).removed


def test_missing_colours_and_normals_and_bad_triangles():
    b = mesh_block_from_msg(NS(x=0, y=0, z=0), _block(colors=False, normals=False, triangles=(0, 1, 2, 0, 1, 9, 2, 1)))
    assert b.normals is None
    assert b.colors.shape == (3, 3)
    assert b.triangles.tolist() == [[0, 1, 2]]  # the one with vertex 9 and the trailing pair are dropped


def test_changes_are_sent_once_and_removals_follow():
    m = MapMirror()
    m.apply(mesh_blocks_from_msg(_mesh([((0, 0, 0), _block()), ((1, 0, 0), _block())])), 0.4, frame="odom")
    assert m.take_all() and not m.pending  # a fresh receiver gets everything, then nothing is pending

    m.apply(mesh_blocks_from_msg(_mesh([((0, 0, 0), _block(n=4, triangles=(0, 1, 2, 0, 2, 3)))])), 0.4)
    m.apply(mesh_blocks_from_msg(_mesh([((0, 0, 0), _block(n=5, triangles=(0, 1, 2)))])), 0.4)  # changed again
    m.apply(mesh_blocks_from_msg(_mesh([((1, 0, 0), _block(n=0, triangles=()))])), 0.4)          # removed
    cleared, changes = m.take_changes()
    assert not cleared
    assert [c.index for c in changes] == [(0, 0, 0), (1, 0, 0)]
    assert len(changes[0].positions) == 5   # only the latest state
    assert changes[1].removed
    assert not m.pending and m.take_changes() == (False, [])
    assert list(m.blocks) == [(0, 0, 0)]


def test_clear_empties_the_map_and_is_passed_on():
    m = MapMirror()
    m.apply(mesh_blocks_from_msg(_mesh([((0, 0, 0), _block())])), 0.4, frame="odom")
    m.take_all()
    m.apply(mesh_blocks_from_msg(_mesh([((2, 0, 0), _block())], clear=True)), 0.4, clear=True)
    cleared, changes = m.take_changes()
    assert cleared and [c.index for c in changes] == [(2, 0, 0)]
    assert list(m.blocks) == [(2, 0, 0)]


def test_a_new_block_size_or_frame_is_a_new_map():
    m = MapMirror()
    m.apply(mesh_blocks_from_msg(_mesh([((0, 0, 0), _block())])), 0.4, frame="odom")
    m.apply(mesh_blocks_from_msg(_mesh([((5, 0, 0), _block())], block_size=0.16)), 0.16, frame="odom")
    cleared, _ = m.take_changes()
    assert cleared and m.block_size == 0.16 and list(m.blocks) == [(5, 0, 0)]
    m.apply(mesh_blocks_from_msg(_mesh([((6, 0, 0), _block())], block_size=0.16, frame="map")), 0.16, frame="map")
    assert m.take_changes()[0] and m.frame == "map" and list(m.blocks) == [(6, 0, 0)]


def _cdr(mesh):
    """Serialize a stand-in Mesh as little-endian CDR, the way the DDS layer does."""
    b = bytearray(b"\x00\x01\x00\x00")

    def align():
        while len(b) % 4:
            b.append(0)

    def seq(items, fmt):
        align()
        b.extend(struct.pack("<I", len(items)))
        for item in items:
            b.extend(struct.pack(fmt, *item))

    b.extend(struct.pack("<iI", 12, 34))
    name = mesh.header.frame_id.encode() + b"\x00"
    align()
    b.extend(struct.pack("<I", len(name)) + name)
    align()
    b.extend(struct.pack("<f", mesh.block_size_m))
    seq([(i.x, i.y, i.z) for i in mesh.block_indices], "<3i")
    align()
    b.extend(struct.pack("<I", len(mesh.blocks)))
    for blk in mesh.blocks:
        seq([(p.x, p.y, p.z) for p in blk.vertices], "<3f")
        seq([(p.x, p.y, p.z) for p in blk.normals], "<3f")
        seq([(c.r, c.g, c.b, c.a) for c in blk.colors], "<4f")
        seq([(t,) for t in blk.triangles], "<i")
    b.append(1 if mesh.clear else 0)
    return bytes(b)


@pytest.mark.parametrize("frame", ["odom", "map", "a_frame_of_eleven"])
def test_the_serialized_message_reads_as_the_message_does(frame):
    mesh = _mesh([((0, 0, 0), _block()), ((1, -2, 3), _block(n=0, triangles=())),
                  ((4, 5, -6), _block(n=4, normals=False, triangles=(0, 1, 2, 0, 2, 3)))], clear=True, frame=frame)
    got = parse_mesh_cdr(_cdr(mesh))
    assert got.frame_id == frame and got.clear and abs(got.block_size - 0.4) < 1e-6
    want = list(mesh_blocks_from_msg(mesh))
    assert [b.index for b in got.blocks] == [b.index for b in want] == [(0, 0, 0), (1, -2, 3), (4, 5, -6)]
    for g, w in zip(got.blocks, want):
        assert g.removed == w.removed
        np.testing.assert_allclose(g.positions, w.positions, atol=1e-6)
        assert np.array_equal(g.colors, w.colors) and np.array_equal(g.triangles, w.triangles)
        assert (g.normals is None) == (w.normals is None)


def test_a_cut_short_message_is_refused():
    data = _cdr(_mesh([((0, 0, 0), _block())]))
    with pytest.raises((ValueError, struct.error)):
        parse_mesh_cdr(data[:-20])


def test_a_real_nvblox_message_reads_back():
    """With nvblox_msgs built (the image has it), check the parser against rclpy's own serialization."""
    msgs = pytest.importorskip("nvblox_msgs.msg")
    serialization = pytest.importorskip("rclpy.serialization")
    from geometry_msgs.msg import Point32
    from std_msgs.msg import ColorRGBA

    m = msgs.Mesh()
    m.header.frame_id = "odom"
    m.block_size_m = 0.4
    m.clear = True
    m.block_indices = [msgs.Index3D(x=2, y=-1, z=0)]
    blk = msgs.MeshBlock()
    blk.vertices = [Point32(x=0.9, y=-0.3, z=0.1), Point32(x=1.1, y=-0.3, z=0.1), Point32(x=1.0, y=-0.2, z=0.1)]
    blk.normals = [Point32(x=0.0, y=0.0, z=1.0)] * 3
    blk.colors = [ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)] * 3
    blk.triangles = [0, 1, 2]
    m.blocks = [blk]
    got = parse_mesh_cdr(serialization.serialize_message(m))
    assert got.frame_id == "odom" and got.clear and got.blocks[0].index == (2, -1, 0)
    np.testing.assert_allclose(got.blocks[0].positions[1], [1.1, -0.3, 0.1], atol=1e-6)
    assert got.blocks[0].colors[0].tolist() == [255, 0, 0] and got.blocks[0].triangles.tolist() == [[0, 1, 2]]


def test_blocks_read_from_bytes_do_not_keep_the_message():
    # A block the map keeps must own its arrays: a view would keep the whole serialized message alive.
    data = _cdr(_mesh([((0, 0, 0), _block())]))
    raw = np.frombuffer(data, np.uint8)
    (block,) = parse_mesh_cdr(data).blocks
    assert len(block.positions) and not np.shares_memory(block.positions, raw)
    assert block.normals is not None and not np.shares_memory(block.normals, raw)
