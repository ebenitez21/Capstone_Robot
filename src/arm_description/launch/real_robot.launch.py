import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("arm_description")
    urdf_path = os.path.join(pkg_dir, "urdf", "robot.urdf")
    with open(urdf_path, "r") as f:
        robot_desc = f.read()

    # Resolve repo root automatically (works in /workspaces/Capstone_Robot AND on Raspberry Pi)
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    if not os.path.exists(os.path.join(repo_root, "stm32_bridge.py")):
        repo_root = "/workspaces/Capstone_Robot"

    port_arg = DeclareLaunchArgument(
        "port",
        default_value="/dev/ttyACM0",
        description="Serial port for STM32 (e.g. /dev/ttyACM0 or /dev/ttyUSB0)",
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc, "use_sim_time": False}],
    )

    foxglove_proc = ExecuteProcess(
        cmd=["ros2", "launch", "foxglove_bridge", "foxglove_bridge_launch.xml"],
        output="screen",
    )

    stm32_proc = ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(repo_root, "stm32_bridge.py"),
            "--ros-args",
            "-p",
            ["port:=", LaunchConfiguration("port")],
        ],
        output="screen",
    )

    sliders_proc = ExecuteProcess(
        cmd=["python3", os.path.join(repo_root, "web_sliders.py")],
        output="screen",
    )

    return LaunchDescription([
        port_arg,
        rsp_node,
        foxglove_proc,
        stm32_proc,
        sliders_proc,
    ])
