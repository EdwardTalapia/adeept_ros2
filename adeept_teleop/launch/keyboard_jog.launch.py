"""Keyboard jog demo: URDF + robot_state_publisher + serial_bridge + jog window + RViz.

  ros2 launch adeept_teleop keyboard_jog.launch.py                 # mock (default)
  ros2 launch adeept_teleop keyboard_jog.launch.py mock:=false armed:=true port:=/dev/ttyACM0

Do NOT also run joint_state_publisher(_gui): serial_bridge is the only
/joint_states source.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    urdf_share = get_package_share_directory("adeept_urdf")
    with open(os.path.join(urdf_share, "urdf", "AdeeptURDF.SLDASM.urdf")) as f:
        robot_description = f.read()
    default_cal = os.path.join(get_package_share_directory("adeept_hardware"),
                               "config", "servo_calibration.yaml")

    cal = LaunchConfiguration("calibration_file")
    mock = LaunchConfiguration("mock")
    armed = LaunchConfiguration("armed")
    port = LaunchConfiguration("port")
    jog_speed = LaunchConfiguration("jog_speed_deg_s")

    return LaunchDescription([
        DeclareLaunchArgument("calibration_file", default_value=default_cal),
        DeclareLaunchArgument("mock", default_value="true"),
        DeclareLaunchArgument("armed", default_value="false",
                              description="Required (true) to open the real serial port"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("jog_speed_deg_s", default_value="10.0"),
        DeclareLaunchArgument("rviz", default_value="true"),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),
        Node(package="adeept_hardware", executable="serial_bridge", output="screen",
             parameters=[{
                 "calibration_file": cal,
                 "mock": ParameterValue(mock, value_type=bool),
                 "armed": ParameterValue(armed, value_type=bool),
                 "port": port,
             }]),
        Node(package="adeept_teleop", executable="keyboard_joint_jog", output="screen",
             parameters=[{
                 "calibration_file": cal,
                 "jog_speed_deg_s": ParameterValue(jog_speed, value_type=float),
             }]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(urdf_share, "rviz", "display.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
