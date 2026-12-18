from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share = get_package_share_directory("draw_path")
    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Open RViz with the bundled guide editor configuration",
        ),
        Node(
            package="draw_path",
            executable="draw_path_manager",
            name="draw_path_manager",
            output="screen",
            parameters=[share + "/config/manager.yaml"],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="draw_path_rviz",
            output="screen",
            arguments=["-d", share + "/rviz/guide_editor.rviz"],
            condition=IfCondition(use_rviz),
        ),
    ])
