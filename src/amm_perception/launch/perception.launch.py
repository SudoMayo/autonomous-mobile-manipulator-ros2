from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="amm_perception",
            executable="object_detector.py",
            name="target_object_detector",
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
    ])
