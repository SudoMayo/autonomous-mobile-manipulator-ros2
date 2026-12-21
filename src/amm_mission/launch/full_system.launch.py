import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("amm_bringup"), "launch", "sim.launch.py")
        )
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("amm_navigation"), "launch", "navigation.launch.py")
        )
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("amm_perception"), "launch", "perception.launch.py")
        )
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("amm_moveit_config"), "launch", "move_group.launch.py")
        )
    )

    # Start Nav2, Perception & MoveIt 2 after Gazebo, EKF & ros2_control controllers initialize
    delayed_stack = TimerAction(
        period=9.0,
        actions=[nav_launch, perception_launch, moveit_launch],
    )

    return LaunchDescription([
        bringup_launch,
        delayed_stack,
    ])
