"""Launch the vendor navigation stack with a session-specific keepout map and info server."""
import json
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    folder = Path(LaunchConfiguration("bundle").perform(context))
    binding = json.loads((folder / "binding.json").read_text())
    topic = binding["topic"]
    nodes = ["rosorin_mask_server", "rosorin_filter_info"]
    return [
        Node(package="nav2_map_server", executable="map_server", name=nodes[0],
             parameters=[{"yaml_filename": str(folder / "mask.yaml"), "topic_name": topic + "/mask",
                          "frame_id": "map"}]),
        Node(package="nav2_map_server", executable="costmap_filter_info_server", name=nodes[1],
             parameters=[{"filter_info_topic": topic + "/info", "type": 0,
                          "mask_topic": topic + "/mask", "base": 0., "multiplier": 1.}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="rosorin_filter_lifecycle",
             parameters=[{"autostart": True, "node_names": nodes}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(binding["entry"]),
                                 launch_arguments=[arg.split(":=", 1) for arg in binding["arguments"]]),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("bundle"), OpaqueFunction(function=setup)])
