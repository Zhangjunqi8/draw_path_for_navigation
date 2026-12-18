"""Start only the map server, guide manager, and drawing-oriented RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    draw_share = get_package_share_directory("draw_path")
    nav2_share = get_package_share_directory("nav2_bringup")
    map_yaml = os.path.join(
        nav2_share, "maps", "tb3_sandbox.yaml"
    )

    return LaunchDescription(
        [
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[
                    {
                        "yaml_filename": map_yaml,
                        "use_sim_time": False,
                        "topic_name": "map",
                        "frame_id": "map",
                    }
                ],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                        "autostart": True,
                        "node_names": ["map_server"],
                        "bond_timeout": 0.0,
                    }
                ],
            ),
            Node(
                package="draw_path",
                executable="draw_path_manager",
                name="draw_path_manager",
                output="screen",
                parameters=[
                    os.path.join(draw_share, "config", "manager.yaml")
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="draw_path_rviz",
                output="screen",
                arguments=[
                    "-d",
                    os.path.join(draw_share, "rviz", "draw_only.rviz"),
                ],
            ),
        ]
    )
