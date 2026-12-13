"""MoveIt 2 move_group (OMPL + Pilz pipelines) for the simulated Panda, optional RViz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from pnp_description.moveit_config import build_moveit_config


def generate_launch_description():
    mc = build_moveit_config()
    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='log',
        parameters=[mc.to_dict(), {'use_sim_time': True,
                                   'publish_robot_description_semantic': True}],
        arguments=['--ros-args', '--log-level', 'warn'])

    rviz = Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', os.path.join(get_package_share_directory('pnp_description'),
                                      'config', 'pnp.rviz')],
        parameters=[mc.robot_description, mc.robot_description_semantic,
                    mc.robot_description_kinematics, mc.planning_pipelines,
                    mc.joint_limits, {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        move_group, rviz,
    ])
