"""Run the Nav2 TurtleBot3 sandbox with draw_path as its global planner."""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


class Nav2Dumper(yaml.SafeDumper):
    pass


def _represent_bool(dumper, value):
    # Nav2's launch parameter substitution evaluates these words. It expects
    # the ROS-convention True/False spelling rather than lowercase true/false.
    return dumper.represent_scalar(
        "tag:yaml.org,2002:bool", "True" if value else "False"
    )


Nav2Dumper.add_representer(bool, _represent_bool)


def python_bool(value):
    normalized = value.strip().lower()
    if normalized in ("true", "1", "yes"):
        return "True"
    if normalized in ("false", "0", "no"):
        return "False"
    raise RuntimeError(f"expected a boolean launch value, got '{value}'")


def launch_setup(context, *args, **kwargs):
    draw_share = get_package_share_directory("draw_path")
    nav2_share = get_package_share_directory("nav2_bringup")
    base_params = LaunchConfiguration("base_params_file").perform(context)

    with open(base_params, encoding="utf-8") as stream:
        params = yaml.safe_load(stream)

    planner_params = params["planner_server"]["ros__parameters"]
    planner_params["planner_plugins"] = ["GridBased"]
    planner_params["GridBased"] = {
        "plugin": "draw_path/GuidedGlobalPlanner",
        "goal_tolerance": 0.30,
        "maximum_start_connection": 0.75,
        "resample_spacing": 0.05,
        "maximum_allowed_cost": 252,
        "check_costmap": True,
        "route_topic": "/draw_path/active_route",
    }

    disable_collision_monitor = python_bool(
        LaunchConfiguration("disable_collision_monitor").perform(context)
    )
    if disable_collision_monitor in ("True", "False"):
        collision_disabled = disable_collision_monitor == "True"
    else:
        collision_disabled = False
    if collision_disabled:
        # The stock simulation enables approach collision monitoring. Keep the
        # lifecycle node present (the stock launch still manages it), but give
        # it no active supervision polygons or observation sources so cmd_vel
        # passes through unchanged. Costmaps and their obstacle checks remain enabled.
        collision_params = params["collision_monitor"]["ros__parameters"]
        if "FootprintApproach" in collision_params:
            collision_params["FootprintApproach"]["enabled"] = False
        if "scan" in collision_params:
            collision_params["scan"]["enabled"] = False

    # lifecycle_manager nodes consume the same generated parameter file as
    # planner_server, so modify the complete bringup file rather than passing
    # a partial overlay only to one process.
    generated = tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        prefix="draw_path_nav2_",
        suffix=".yaml",
        delete=False,
    )
    with generated:
        yaml.dump(
            params,
            generated,
            Dumper=Nav2Dumper,
            sort_keys=False,
        )

    use_rviz = python_bool(LaunchConfiguration("use_rviz").perform(context))
    headless = python_bool(LaunchConfiguration("headless").perform(context))
    autostart = python_bool(
        LaunchConfiguration("autostart").perform(context)
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_share,
                "launch",
                "tb3_simulation_launch.py",
            )
        ),
        launch_arguments={
            "params_file": generated.name,
            "use_rviz": use_rviz,
            "rviz_config_file": os.path.join(
                draw_share, "rviz", "guide_editor.rviz"
            ),
            "headless": headless,
            "autostart": autostart,
            "use_sim_time": "true",
        }.items(),
    )

    manager = Node(
        package="draw_path",
        executable="draw_path_manager",
        name="draw_path_manager",
        output="screen",
        parameters=[os.path.join(draw_share, "config", "manager.yaml")],
    )
    return [simulation, manager]


def generate_launch_description():
    nav2_share = get_package_share_directory("nav2_bringup")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Open RViz with the draw_path editor tools",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="true",
                description="Run Gazebo without its graphical client",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Automatically activate the Nav2 lifecycle nodes",
            ),
            DeclareLaunchArgument(
                "disable_collision_monitor",
                default_value="true",
                description=(
                    "Disable collision monitor polygons and laser observation "
                    "sources for simulation testing"
                ),
            ),
            DeclareLaunchArgument(
                "base_params_file",
                default_value=os.path.join(
                    nav2_share, "params", "nav2_params.yaml"
                ),
                description="Stock Nav2 parameters to modify and load",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
