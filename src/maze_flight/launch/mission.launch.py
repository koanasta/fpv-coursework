import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("maze_flight")
    params = os.path.join(pkg, "config", "params.yaml")
    slam_params = os.path.join(pkg, "config", "slam.yaml")

    route = LaunchConfiguration("route")
    safety_margin = LaunchConfiguration("safety_margin")
    max_speed = LaunchConfiguration("max_speed")
    smoothing = LaunchConfiguration("smoothing")
    run_tag = LaunchConfiguration("run_tag")
    results_dir = LaunchConfiguration("results_dir")

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("slam_toolbox"), "launch",
                         "online_async_launch.py")),
        launch_arguments={"slam_params_file": slam_params, "use_sim_time": "true"}.items(),
    )

    planner = Node(
        package="maze_flight",
        executable="planner_node",
        name="planner_node",
        output="screen",
        parameters=[params, {"safety_margin": safety_margin, "smoothing": smoothing}],
    )

    mission = Node(
        package="maze_flight",
        executable="mission_node",
        name="mission_node",
        output="screen",
        parameters=[params, route, {
            "safety_margin": safety_margin,
            "max_speed": max_speed,
            "smoothing": smoothing,
            "run_tag": run_tag,
            "results_dir": results_dir,
        }],
    )

    spawner = Node(
        package="maze_flight",
        executable="obstacle_spawner",
        name="obstacle_spawner",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "trigger_goal": LaunchConfiguration("obstacle_goal"),
            "delay": LaunchConfiguration("obstacle_delay"),
            "seed": LaunchConfiguration("obstacle_seed"),
            "safety_margin": safety_margin,
        }],
        condition=IfCondition(LaunchConfiguration("dynamic_obstacle")),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(pkg, "config", "mission.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    stop_after_mission = RegisterEventHandler(
        OnProcessExit(target_action=mission, on_exit=[EmitEvent(event=Shutdown())])
    )

    return LaunchDescription([
        DeclareLaunchArgument("route", default_value=os.path.join(pkg, "config", "route_r08.yaml")),
        DeclareLaunchArgument("safety_margin", default_value="0.7"),
        DeclareLaunchArgument("max_speed", default_value="0.7"),
        DeclareLaunchArgument("smoothing", default_value="until_no_change"),
        DeclareLaunchArgument("run_tag", default_value="run"),
        DeclareLaunchArgument("results_dir", default_value="results"),
        DeclareLaunchArgument("dynamic_obstacle", default_value="false"),
        DeclareLaunchArgument("obstacle_goal", default_value="1"),
        DeclareLaunchArgument("obstacle_delay", default_value="5.0"),
        DeclareLaunchArgument("obstacle_seed", default_value="-1"),
        DeclareLaunchArgument("rviz", default_value="false"),
        slam,
        planner,
        mission,
        spawner,
        rviz,
        stop_after_mission,
    ])
