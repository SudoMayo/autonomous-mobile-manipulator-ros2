import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory("amm_description")
    bringup_share = get_package_share_directory("amm_bringup")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    xacro_file = os.path.join(desc_share, "urdf", "amm_robot.urdf.xacro")
    controllers_yaml = os.path.join(bringup_share, "config", "amm_controllers.yaml")
    bridge_yaml = os.path.join(bringup_share, "config", "ros_gz_bridge.yaml")
    ekf_yaml = os.path.join(bringup_share, "config", "ekf.yaml")
    world_file = os.path.join(bringup_share, "worlds", "indoor_lab.sdf")

    gz_resource_path = os.path.dirname(desc_share)
    if "GZ_SIM_RESOURCE_PATH" in os.environ:
        gz_resource_path = gz_resource_path + ":" + os.environ["GZ_SIM_RESOURCE_PATH"]

    robot_description = ParameterValue(
        Command([
            "xacro ", xacro_file,
            " use_sim:=true",
            " controllers_yaml:=", controllers_yaml,
        ]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "amm_robot",
            "-topic", "robot_description",
            "-x", "0.0", "-y", "0.0", "-z", "0.12",
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{
            "config_file": bridge_yaml,
            "use_sim_time": True,
        }],
        output="screen",
    )

    cmd_vel_relay = Node(
        package="amm_bringup",
        executable="cmd_vel_relay.py",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[ekf_yaml],
        output="screen",
    )

    startup_detach = Node(
        package="amm_bringup",
        executable="startup_detach.py",
        output="screen",
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    diff_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=gz_resource_path),
        gazebo,
        rsp,
        spawn_robot,
        bridge,
        cmd_vel_relay,
        ekf_node,
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_robot, on_exit=[jsb_spawner, startup_detach])
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=jsb_spawner, on_exit=[diff_spawner, arm_spawner, gripper_spawner])
        ),
    ])
