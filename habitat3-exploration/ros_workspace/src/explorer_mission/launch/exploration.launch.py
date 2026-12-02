import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _explore_node(context, *_args, **_kwargs):
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    params = [{
        "map_frame": arg("map_frame"),
        "base_frame": arg("base_frame"),
        "navigation_mode": arg("navigation_mode"),
        "frontier_detection_radius": float(arg("frontier_detection_radius")),
        "frontier_exclusion_radius": float(arg("frontier_exclusion_radius")),
        "publish_debug_topics": arg("publish_debug_topics").lower() == "true",
        "brain_id": arg("brain_id"),
        "dfs_prefer_highest_openness": True,
        "wait_for_start_signal": arg("wait_for_start_signal").lower() == "true",
    }]
    extra = arg("antistuck_params_file").strip()
    if extra:
        params.append(extra)
    return [Node(
        package="explorer_mission",
        executable="explore_node",
        name="explore",
        parameters=params,
        output="screen",
    )]


def generate_launch_description() -> LaunchDescription:
    map_frame = LaunchConfiguration("map_frame")
    base_frame = LaunchConfiguration("base_frame")
    grid_topic = LaunchConfiguration("grid_topic")
    driver_backend = LaunchConfiguration("driver_backend")
    habitat_socket_path = LaunchConfiguration("habitat_socket_path")
    publish_hz = LaunchConfiguration("publish_hz")
    use_privileged_map = LaunchConfiguration("use_privileged_map")

    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("explorer_bridge"),
                "launch",
                "habitat_sim.launch.py",
            ])
        ]),
        launch_arguments={
            "driver_backend": driver_backend,
            "habitat_socket_path": habitat_socket_path,
            "publish_hz": publish_hz,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("grid_topic", default_value="/grid_map"),
        DeclareLaunchArgument("driver_backend", default_value="habitat"),
        DeclareLaunchArgument("habitat_socket_path", default_value="/tmp/habitat_engine.sock"),
        DeclareLaunchArgument("publish_hz", default_value="15.0"),
        DeclareLaunchArgument("use_privileged_map", default_value="false"),
        DeclareLaunchArgument("navigation_mode", default_value="discrete"),
        DeclareLaunchArgument("frontier_detection_radius", default_value="50.0"),
        DeclareLaunchArgument("frontier_exclusion_radius", default_value="1.0"),
        DeclareLaunchArgument("publish_debug_topics", default_value="false"),
        DeclareLaunchArgument("brain_id", default_value="vlm_tree_dfs"),
        DeclareLaunchArgument("antistuck_params_file", default_value=""),
        DeclareLaunchArgument(
            "wait_for_start_signal",
            default_value=os.environ.get("EXPLORER_WAIT_FOR_START", "false"),
        ),

        bridge_launch,

        Node(
            package="explorer_bridge",
            executable="habitat_map_node",
            name="habitat_map_node",
            condition=IfCondition(use_privileged_map),
            parameters=[{
                "habitat_socket_path": habitat_socket_path,
                "grid_topic": grid_topic,
                "map_frame": map_frame,
                "publish_hz": 1.0,
            }],
            output="screen",
        ),
        Node(
            package="explorer_mission",
            executable="actions_node",
            name="actions",
            parameters=[{
                "map_frame": map_frame,
                "base_frame": base_frame,
                "image_topic": "/image_data",
                "rotate_steps": 36,
            }],
            output="screen",
        ),
        Node(
            package="explorer_mission",
            executable="frontier_vlm_client_node",
            name="frontier_vlm_client",
            output="screen",
        ),
        OpaqueFunction(function=_explore_node),
        Node(
            package="explorer_mission",
            executable="maprender_node",
            name="map_renderer",
            output="screen",
        ),
        Node(
            package="explorer_mission",
            executable="current_frontier_view_node",
            name="current_frontier_view",
            output="screen",
        ),
        Node(
            package="explorer_mission",
            executable="exploration_status_hud_node",
            name="exploration_status_hud",
            output="screen",
        ),
        Node(
            package="explorer_mission",
            executable="vlm_node",
            name="vlm_server",
            output="screen",
        ),
    ])
