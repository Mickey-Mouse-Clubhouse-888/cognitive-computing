import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    esp32_ip_arg = DeclareLaunchArgument(
        "esp32_ip",
        default_value="192.168.4.1",
        description="Wi-Fi IP address (or hostname) printed by ESP32 Serial Monitor",
    )
    esp32_port_arg = DeclareLaunchArgument(
        "esp32_port",
        default_value="8888",
        description="UDP port on ESP32 hardware bridge",
    )
    lidar_source_arg = DeclareLaunchArgument(
        "lidar_source",
        default_value="esp32_udp",
        description="'esp32_udp' (Option 1 Wi-Fi) or 'serial' (direct CP2102 USB-TTL adapter)",
    )
    serial_port_arg = DeclareLaunchArgument(
        "serial_port",
        default_value="/dev/ttyUSB0",
        description="Serial device when lidar_source:=serial",
    )
    dry_run_arg = DeclareLaunchArgument(
        "dry_run",
        default_value="false",
        description="Set 'true' for bench testing (live LiDAR + AI decisions, motors forced off)",
    )
    enable_pilot_arg = DeclareLaunchArgument(
        "enable_reactive_pilot",
        default_value="true",
        description="Set 'true' before physical map/Nav2 is built; set 'false' when using Nav2",
    )
    cruise_speed_arg = DeclareLaunchArgument(
        "cruise_speed_mps",
        default_value="0.18",
        description="Forward cruise speed (m/s) when Cognitive AI outputs CONTINUE",
    )
    lidar_yaw_offset_arg = DeclareLaunchArgument(
        "lidar_yaw_offset_deg",
        default_value="0.0",
        description="Mounting rotation offset of LD14 LiDAR relative to robot front (+X), in degrees",
    )
    baseline_mode_arg = DeclareLaunchArgument(
        "baseline_mode",
        default_value="false",
        description="False = Fuzzy + Rule-Based Cognitive AI; True = fixed threshold baseline",
    )

    nodes = [
        esp32_ip_arg,
        esp32_port_arg,
        lidar_source_arg,
        serial_port_arg,
        dry_run_arg,
        enable_pilot_arg,
        cruise_speed_arg,
        lidar_yaw_offset_arg,
        baseline_mode_arg,
    ]

    # Publish real robot TF tree (base_footprint -> base_link -> laser_frame / imu_link) for RViz2 & SLAM
    try:
        sim_share = get_package_share_directory("navichair_sim")
        xacro_file = os.path.join(sim_share, "urdf", "navichair.urdf.xacro")
        if os.path.exists(xacro_file):
            robot_desc = xacro.process_file(xacro_file).toxml()
            nodes.append(
                Node(
                    package="robot_state_publisher",
                    executable="robot_state_publisher",
                    parameters=[{"robot_description": robot_desc, "use_sim_time": False}],
                    output="screen",
                )
            )
    except PackageNotFoundError:
        pass

    # 1. ESP32 Wi-Fi UDP / Serial Hardware Bridge (/scan, /imu, /odom, /cmd_vel)
    nodes.append(
        Node(
            package="navichair_cognitive",
            executable="esp32_bridge_node",
            name="esp32_bridge_node",
            parameters=[
                {
                    "esp32_ip": LaunchConfiguration("esp32_ip"),
                    "esp32_port": LaunchConfiguration("esp32_port"),
                    "lidar_source": LaunchConfiguration("lidar_source"),
                    "serial_port": LaunchConfiguration("serial_port"),
                    "dry_run": LaunchConfiguration("dry_run"),
                    "lidar_yaw_offset_deg": LaunchConfiguration("lidar_yaw_offset_deg"),
                }
            ],
            output="screen",
        )
    )

    # 2. Core Cognitive AI Node (FuzzyNavigationController + RuleBasedReasoner + WorkingMemory)
    nodes.append(
        Node(
            package="navichair_cognitive",
            executable="cognitive_node",
            name="navichair_cognitive_node",
            parameters=[
                {
                    "use_sim_time": False,
                    "baseline_mode": LaunchConfiguration("baseline_mode"),
                }
            ],
            output="screen",
        )
    )

    # 3. Map-free Cognitive Reactive Pilot (drives wheels according to AI decisions before map is built)
    nodes.append(
        Node(
            package="navichair_cognitive",
            executable="hardware_pilot_node",
            name="cognitive_hardware_pilot_node",
            condition=IfCondition(LaunchConfiguration("enable_reactive_pilot")),
            parameters=[
                {
                    "cruise_speed_mps": LaunchConfiguration("cruise_speed_mps"),
                }
            ],
            output="screen",
        )
    )

    return LaunchDescription(nodes)
