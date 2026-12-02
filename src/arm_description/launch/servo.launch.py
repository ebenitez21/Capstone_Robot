import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def load_yaml(package_name, file_path):
    pkg_path = get_package_share_directory(package_name)
    with open(os.path.join(pkg_path, file_path), 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    pkg_share = get_package_share_directory('arm_description')

    with open(os.path.join(pkg_share, 'urdf', 'robot.urdf'), 'r') as f:
        robot_description = {'robot_description': f.read()}

    with open(os.path.join(pkg_share, 'config', 'eb65.srdf'), 'r') as f:
        robot_description_semantic = {'robot_description_semantic': f.read()}

    kinematics_yaml = {'robot_description_kinematics': load_yaml('arm_description', 'config/kinematics.yaml')}
    servo_params = {'moveit_servo': load_yaml('arm_description', 'config/servo_config.yaml')['moveit_servo']}

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node',
        parameters=[
            servo_params,
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            {'use_sim_time': True},
        ],
        output='screen',
    )

    return LaunchDescription([servo_node])
