"""map_stream_node: nvblox's mesh (and the robot's pose in it) to the UI over RMSS. See the node's docstring."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# name, default, type, description
_ARGS = [
    ("mesh_topic", "/nvblox_node/mesh", str, "nvblox's mesh (nvblox_msgs/msg/Mesh)"),
    ("ue_host", "127.0.0.1", str, "IP address of the UE instance"),
    ("ue_stream_port", "30030", int, "UE RMSS streaming server port"),
    ("ue_stream_reconnect_period", "3.0", float, "seconds between connect attempts while UE is unreachable"),
    ("map_channel", "200", int, "RMSS channel the map goes on (the UI's ARammsMapMesh listens on 200)"),
    ("map_layer", "mesh", str, "map layer name, for a UI showing more than one"),
    ("ue_send_timeout", "5.0", float, "seconds one message may take to send (all of it) before the connection is dropped; 0: no limit"),
    ("map_frame", "", str, "the frame the mesh is expected in (a mesh in another is reported); the map goes in the mesh's own frame"),
    ("base_frame", "base_link", str, "the robot's frame, whose pose in the map is sent"),
    ("voxel_size", "0.0", float, "nvblox's voxel size (m), for display; 0: the block size / 8"),
    ("send_rate_hz", "2.0", float, "how often the blocks changed since the last send are sent"),
    ("pose_rate_hz", "15.0", float, "how often the robot's pose is sent (when it moved)"),
    ("max_message_kb", "256", int, "the largest MESH_BLOCKS message"),
]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text) for name, default, _, text in _ARGS]
        + [
            Node(
                package="rammp_ui_bridge",
                executable="map_stream_node",
                name="map_stream_node",
                output="screen",
                parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=kind) for name, _, kind, _ in _ARGS}],
            )
        ]
    )
