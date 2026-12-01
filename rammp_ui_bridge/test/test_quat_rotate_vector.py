"""Unit tests for ``_quat_rotate_vector`` (issue #7's object-pose TF
conversion helper) -- pure math, no ROS2 graph/rclpy.init() needed.
"""

import math

from rammp_ui_bridge.ros.ui_bridge_node import _quat_rotate_vector


def test_identity_quaternion_leaves_vector_unchanged():
    v = _quat_rotate_vector((0.0, 0.0, 0.0, 1.0), (1.0, 2.0, 3.0))
    assert math.isclose(v[0], 1.0, abs_tol=1e-9)
    assert math.isclose(v[1], 2.0, abs_tol=1e-9)
    assert math.isclose(v[2], 3.0, abs_tol=1e-9)


def test_90deg_about_z_maps_x_axis_onto_y_axis():
    # qz = sin(45deg), qw = cos(45deg): a +90deg rotation about Z.
    half = math.radians(90.0) / 2.0
    q = (0.0, 0.0, math.sin(half), math.cos(half))
    v = _quat_rotate_vector(q, (1.0, 0.0, 0.0))
    assert math.isclose(v[0], 0.0, abs_tol=1e-9)
    assert math.isclose(v[1], 1.0, abs_tol=1e-9)
    assert math.isclose(v[2], 0.0, abs_tol=1e-9)


def test_rotation_preserves_vector_magnitude():
    half = math.radians(37.0) / 2.0
    # An arbitrary (normalized) rotation axis/angle, not aligned to any axis.
    axis = (0.2672612419124244, 0.5345224838248488, 0.8017837257372732)
    q = (axis[0] * math.sin(half), axis[1] * math.sin(half), axis[2] * math.sin(half), math.cos(half))
    v = _quat_rotate_vector(q, (3.0, -4.0, 5.0))
    original_mag = math.sqrt(3.0**2 + 4.0**2 + 5.0**2)
    rotated_mag = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    assert math.isclose(original_mag, rotated_mag, rel_tol=1e-9)
