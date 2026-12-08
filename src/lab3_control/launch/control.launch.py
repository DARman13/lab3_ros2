import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("lab3_control")
    xacro_file = os.path.join(pkg, "urdf", "single_joint.urdf.xacro")
    controllers = os.path.join(pkg, "config", "controllers.yaml")

    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"robot_description": robot_description}, controllers],
        output="screen",
    )

    # Перший контролер активний одразу, другий завантажується неактивним
    spawn_p = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["p_controller", "--controller-manager", "/controller_manager"],
    )
    spawn_p_comp = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["p_controller_compensated", "--inactive",
                   "--controller-manager", "/controller_manager"],
    )

    return LaunchDescription([control_node, spawn_p, spawn_p_comp])
