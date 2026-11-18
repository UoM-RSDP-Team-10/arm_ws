"""Start the myCobot driver. On the Pi: ros2 launch mycobot_pi_driver driver.launch.py

Arguments override config/driver.yaml, e.g. connection:=fake dry_run:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument("connection", default_value="serial", description="serial | socket | fake"),
        DeclareLaunchArgument("dry_run", default_value="false"),
        DeclareLaunchArgument("stream_speed", default_value="15"),
        DeclareLaunchArgument("speed_gain", default_value="0.2", description="stream speed units per deg/s"),
        DeclareLaunchArgument("min_stream_speed", default_value="1", description="stream mode: lowest speed sent (= stream_speed for a fixed speed)"),
        DeclareLaunchArgument("command_rate", default_value="10.0", description="streamed commands per second"),
        DeclareLaunchArgument("state_rate", default_value="10.0", description="/joint_states per second"),
        DeclareLaunchArgument("motion_mode", default_value="stream", description="stream | corners | queue"),
        DeclareLaunchArgument("monitor_motion", default_value="false", description="read the arm while it moves"),
        DeclareLaunchArgument("segment_tolerance_deg", default_value="3.0", description="corners/queue: path tolerance between commands"),
    ]
    driver = Node(
        package="mycobot_pi_driver",
        executable="driver_node",
        name="mycobot_driver",
        output="screen",
        parameters=[
            PathJoinSubstitution([FindPackageShare("mycobot_pi_driver"), "config", "driver.yaml"]),
            {
                "connection": LaunchConfiguration("connection"),
                "dry_run": LaunchConfiguration("dry_run"),
                "stream_speed": LaunchConfiguration("stream_speed"),
                "min_stream_speed": LaunchConfiguration("min_stream_speed"),
                "speed_gain": LaunchConfiguration("speed_gain"),
                "command_rate": LaunchConfiguration("command_rate"),
                "state_rate": LaunchConfiguration("state_rate"),
                "motion_mode": LaunchConfiguration("motion_mode"),
                "monitor_motion": LaunchConfiguration("monitor_motion"),
                "segment_tolerance_deg": LaunchConfiguration("segment_tolerance_deg"),
            },
        ],
    )
    return LaunchDescription(args + [driver])
