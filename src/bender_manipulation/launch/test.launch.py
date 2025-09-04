from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Ruta al demo.launch.py del paquete bender_moveit
    moveit_demo_launch_path = os.path.join(
        get_package_share_directory('bender_moveit'),
        'launch',
        'demo.launch.py'
    )

    # Incluir el launch de MoveIt
    moveit_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(moveit_demo_launch_path)
    )

    # Nodo personalizado de bender_manipulation
    my_node = Node(
        package='bender_manipulation',
        executable='dynamixel_node.py',  # Reemplaza con el nombre real del ejecutable
        name='bender_joint_controller',
        output='screen'
    )

    return LaunchDescription([
        moveit_demo,
        my_node
    ])
