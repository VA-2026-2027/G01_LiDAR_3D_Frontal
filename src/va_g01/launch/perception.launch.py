import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("va_g01"),
        "config",
        "params.yaml",
    )

    namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value="g01",
        description="Namespace ROS 2 para os tópicos publicados (por omissão: g01).",
    )
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="Caminho para o ficheiro YAML de parâmetros do perception_node.",
    )
    enable_viz_arg = DeclareLaunchArgument(
        "enable_visualization",
        default_value="true",
        description="Arrancar também o visualization_node (MarkerArrays para Foxglove/RViz2).",
    )

    perception_node = Node(
        package="va_g01",
        executable="perception_node",
        name="perception_node",
        namespace=LaunchConfiguration("namespace"),
        parameters=[LaunchConfiguration("params_file")],
        output="screen",
    )

    visualization_node = Node(
        package="va_g01",
        executable="visualization_node",
        name="visualization_node",
        namespace=LaunchConfiguration("namespace"),
        condition=IfCondition(LaunchConfiguration("enable_visualization")),
        output="screen",
    )

    return LaunchDescription(
        [
            namespace_arg,
            params_file_arg,
            enable_viz_arg,
            perception_node,
            visualization_node,
        ]
    )
