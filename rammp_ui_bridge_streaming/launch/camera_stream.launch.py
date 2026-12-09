from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ue_host",
                default_value="127.0.0.1",
                description="IP address of the UE instance running the RMSS streaming server",
            ),
            DeclareLaunchArgument(
                "ue_stream_port",
                default_value="30030",
                description="UE RMSS streaming server port (§5.2.A camera base layer)",
            ),
            DeclareLaunchArgument(
                "ue_stream_reconnect_period",
                default_value="3.0",
                description="Seconds between reconnect attempts while disconnected from UE",
            ),
            DeclareLaunchArgument(
                "scene_camera_color_topic",
                default_value="/scene_camera/color/image_raw",
                description="Scene camera's raw color image topic (§3.2)",
            ),
            DeclareLaunchArgument(
                "scene_camera_color_camera_info_topic",
                default_value="/scene_camera/color/camera_info",
                description=(
                    "Scene camera color's CameraInfo topic -- intrinsics "
                    "(fx/fy/cx/cy) attached to every color frame sent to UE (§7)"
                ),
            ),
            DeclareLaunchArgument(
                "scene_camera_depth_topic",
                default_value="/scene_camera/depth/image_rect_raw",
                description="Scene camera's raw depth image topic (§3.2)",
            ),
            DeclareLaunchArgument(
                "scene_camera_depth_camera_info_topic",
                default_value="/scene_camera/depth/camera_info",
                description=(
                    "Scene camera depth's CameraInfo topic -- intrinsics "
                    "(fx/fy/cx/cy) attached to every depth frame sent to UE (§7)"
                ),
            ),
            DeclareLaunchArgument(
                "tf_base_frame",
                default_value="base_link",
                description="TF root frame the scene camera's extrinsics are resolved relative to (§7)",
            ),
            DeclareLaunchArgument(
                "scene_camera_tf_frame",
                default_value="scene_camera",
                description="Scene camera's own static TF frame, looked up for its extrinsics (§7)",
            ),
            DeclareLaunchArgument(
                "engine_overlay_topic",
                default_value="/engine_overlay/image_raw",
                description=(
                    "Raw shared engine-overlay camera topic (§3.3.1) -- this node "
                    "validates each frame's token itself via its own "
                    "acquire_control/release_control, independent of ui_bridge_node"
                ),
            ),
            DeclareLaunchArgument(
                "forward_fisheye_cameras",
                default_value="true",
                description=(
                    "Forward the chair's fisheye cameras (fisheye_cameras, default the six "
                    "GMSL fisheyes; set the list in a params file) with their equidistant "
                    "lens and TF pose -- docs/NODE_INTERFACE.md §5.2.A, Fisheye layer"
                ),
            ),
            DeclareLaunchArgument(
                "fisheye_max_fps",
                default_value="10.0",
                description="Most frames a second sent per fisheye (<= 0: every frame; they publish 30)",
            ),
            DeclareLaunchArgument(
                "fisheye_send_compressed",
                default_value="true",
                description=(
                    "Send the fisheyes' JPEG frames as they are, for RammsUI to decode "
                    "(needs ramms-streaming's JPEG sink); false decodes them here to bgra8"
                ),
            ),
            DeclareLaunchArgument(
                "fisheye_scale",
                default_value="1.0",
                description=(
                    "Frames decoded here (fisheye_send_compressed:=false, or raw topics) are "
                    "resized by this before sending (1.0: 1280x800 as published)"
                ),
            ),
            DeclareLaunchArgument(
                "forward_wrist_camera",
                default_value="true",
                description=(
                    "Forward the wrist camera's RGB-D too (camera/wrist/color and camera/wrist/depth), "
                    "posed from TF at each frame's stamp"
                ),
            ),
            DeclareLaunchArgument(
                "wrist_camera_color_topic",
                default_value="/wrist_camera/color/image_raw",
                description="Wrist camera's raw color image topic",
            ),
            DeclareLaunchArgument(
                "wrist_camera_color_camera_info_topic",
                default_value="/wrist_camera/color/camera_info",
                description="Wrist camera's color CameraInfo (its intrinsics)",
            ),
            DeclareLaunchArgument(
                "wrist_camera_depth_topic",
                default_value="/wrist_camera/depth/image_rect_raw",
                description="Wrist camera's raw depth image topic (registered to its color)",
            ),
            DeclareLaunchArgument(
                "wrist_camera_depth_camera_info_topic",
                default_value="/wrist_camera/depth/camera_info",
                description="Wrist camera's depth CameraInfo (its intrinsics)",
            ),
            DeclareLaunchArgument(
                "wrist_camera_tf_frame",
                default_value="",
                description=(
                    "Body frame the wrist camera's pose is looked up for; empty: each image's own "
                    "(optical) frame_id"
                ),
            ),
            DeclareLaunchArgument(
                "wrist_camera_color_channel",
                default_value="3",
                description="RMSS channel of the wrist camera's color (not 0-2 or a fisheye's)",
            ),
            DeclareLaunchArgument(
                "wrist_camera_depth_channel",
                default_value="4",
                description="RMSS channel of the wrist camera's depth (not 0-2 or a fisheye's)",
            ),
            Node(
                package="rammp_ui_bridge_streaming",
                executable="camera_stream_node",
                name="camera_stream_node",
                output="screen",
                emulate_tty=True,
                respawn=False,
                parameters=[
                    {
                        "ue_host": LaunchConfiguration("ue_host"),
                        "ue_stream_port": LaunchConfiguration("ue_stream_port"),
                        "ue_stream_reconnect_period": LaunchConfiguration(
                            "ue_stream_reconnect_period"
                        ),
                        "scene_camera_color_topic": LaunchConfiguration(
                            "scene_camera_color_topic"
                        ),
                        "scene_camera_color_camera_info_topic": LaunchConfiguration(
                            "scene_camera_color_camera_info_topic"
                        ),
                        "scene_camera_depth_topic": LaunchConfiguration(
                            "scene_camera_depth_topic"
                        ),
                        "scene_camera_depth_camera_info_topic": LaunchConfiguration(
                            "scene_camera_depth_camera_info_topic"
                        ),
                        "tf_base_frame": LaunchConfiguration("tf_base_frame"),
                        "scene_camera_tf_frame": LaunchConfiguration(
                            "scene_camera_tf_frame"
                        ),
                        "engine_overlay_topic": LaunchConfiguration(
                            "engine_overlay_topic"
                        ),
                        "forward_wrist_camera": ParameterValue(
                            LaunchConfiguration("forward_wrist_camera"), value_type=bool
                        ),
                        "wrist_camera_color_topic": LaunchConfiguration("wrist_camera_color_topic"),
                        "wrist_camera_color_camera_info_topic": LaunchConfiguration(
                            "wrist_camera_color_camera_info_topic"
                        ),
                        "wrist_camera_depth_topic": LaunchConfiguration("wrist_camera_depth_topic"),
                        "wrist_camera_depth_camera_info_topic": LaunchConfiguration(
                            "wrist_camera_depth_camera_info_topic"
                        ),
                        "wrist_camera_tf_frame": LaunchConfiguration("wrist_camera_tf_frame"),
                        "wrist_camera_color_channel": ParameterValue(
                            LaunchConfiguration("wrist_camera_color_channel"), value_type=int
                        ),
                        "wrist_camera_depth_channel": ParameterValue(
                            LaunchConfiguration("wrist_camera_depth_channel"), value_type=int
                        ),
                        "forward_fisheye_cameras": LaunchConfiguration(
                            "forward_fisheye_cameras"
                        ),
                        # Typed: "fisheye_max_fps:=0" or "fisheye_scale:=1" would
                        # otherwise reach the node as integers, which its double
                        # parameters refuse at startup.
                        "fisheye_send_compressed": ParameterValue(
                            LaunchConfiguration("fisheye_send_compressed"), value_type=bool
                        ),
                        "fisheye_max_fps": ParameterValue(
                            LaunchConfiguration("fisheye_max_fps"), value_type=float
                        ),
                        "fisheye_scale": ParameterValue(
                            LaunchConfiguration("fisheye_scale"), value_type=float
                        ),
                    }
                ],
            ),
        ]
    )
