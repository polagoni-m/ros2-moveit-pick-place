"""Full stack: Gazebo cell + ros2_control, MoveIt 2 move_group, RGB-D detector,
sim grasp-attach helper and the behaviour-tree task node.

  ros2 launch pnp_task pick_place.launch.py                # headless
  ros2 launch pnp_task pick_place.launch.py headless:=false rviz:=true
  ros2 service call /pnp/run_task pnp_interfaces/srv/RunTask "{use_ground_truth: false}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from pnp_description.moveit_config import build_moveit_config


def generate_launch_description():
    desc = get_package_share_directory('pnp_description')
    task_share = get_package_share_directory('pnp_task')
    objects = os.path.join(desc, 'config', 'objects.yaml')
    mc = build_moveit_config()

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'sim.launch.py')),
        launch_arguments={'headless': LaunchConfiguration('headless'),
                          'demo_camera': LaunchConfiguration('demo_camera')}.items())
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'moveit.launch.py')),
        launch_arguments={'rviz': LaunchConfiguration('rviz')}.items())

    detector = Node(
        package='pnp_perception', executable='detector_node', output='screen',
        parameters=[{'use_sim_time': True, 'objects_file': objects}])
    attach = Node(
        package='pnp_eval', executable='sim_attach_node', output='screen',
        parameters=[{'use_sim_time': True, 'objects_file': objects}])
    task = Node(
        package='pnp_task', executable='task_node', output='screen',
        parameters=[mc.robot_description, mc.robot_description_semantic,
                    mc.robot_description_kinematics, mc.joint_limits,
                    os.path.join(task_share, 'config', 'task.yaml'),
                    {'use_sim_time': True, 'objects_file': objects,
                     'use_sim_attach': ParameterValue(LaunchConfiguration('sim_attach'),
                                                     value_type=bool)}])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('demo_camera', default_value='false'),
        DeclareLaunchArgument('sim_attach', default_value='true',
                              description='false = friction-only grasps (ablation)'),
        sim,
        # move_group and the task node start once the controllers are likely up; the task
        # node additionally blocks until move_group's action servers exist.
        TimerAction(period=8.0, actions=[moveit, detector, attach]),
        TimerAction(period=12.0, actions=[task]),
    ])
