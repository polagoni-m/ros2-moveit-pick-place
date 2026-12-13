"""Gazebo Harmonic cell + Panda with gz_ros2_control, RGB-D camera bridge and controllers."""
import os

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

from pnp_description.moveit_config import build_moveit_config


def generate_launch_description():
    share = get_package_share_directory("pnp_description")
    world = os.path.join(share, "worlds", "pnp_cell.sdf")
    headless = LaunchConfiguration("headless")

    moveit_config = build_moveit_config()
    robot_description = moveit_config.robot_description

    # Gazebo must resolve package://moveit_resources_panda_description/... meshes.
    resource_paths = [
        os.path.join(get_package_prefix("moveit_resources_panda_description"), "share"),
        os.path.join(get_package_prefix("pnp_description"), "share"),
    ]
    existing = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    set_res = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.pathsep.join(resource_paths + ([existing] if existing else [])))

    gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={"gz_args": f"-r -s --headless-rendering {world}",
                          "on_exit_shutdown": "true"}.items(),
        condition=IfCondition(headless))
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={"gz_args": f"-r {world}", "on_exit_shutdown": "true"}.items(),
        condition=UnlessCondition(headless))

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="log", parameters=[robot_description, {"use_sim_time": True}])

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "panda",
                            "-x", "0", "-y", "0", "-z", "0"])

    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
                  parameters=[{"config_file": os.path.join(share, "config", "gz_bridge.yaml"),
                               "use_sim_time": True}])

    # Camera extrinsics, identical to the <pose> of the rgbd_camera model in the world.
    cam_tf = Node(package="tf2_ros", executable="static_transform_publisher", output="log",
                  arguments=["--x", "0.5", "--y", "0", "--z", "1.0",
                             "--roll", "0", "--pitch", "1.5707963", "--yaw", "0",
                             "--frame-id", "world", "--child-frame-id", "camera_link"],
                  parameters=[{"use_sim_time": True}])
    cam_optical_tf = Node(package="tf2_ros", executable="static_transform_publisher", output="log",
                          arguments=["--roll", "-1.5707963", "--pitch", "0", "--yaw", "-1.5707963",
                                     "--frame-id", "camera_link",
                                     "--child-frame-id", "camera_optical_frame"],
                          parameters=[{"use_sim_time": True}])

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[name, "--controller-manager-timeout", "120"])

    jsb = spawner("joint_state_broadcaster")
    arm = spawner("panda_arm_controller")
    hand = spawner("panda_hand_controller")
    after_spawn = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb]))
    after_jsb = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, hand]))

    # Oblique RGB camera for recording the demo GIF; only bridged (and therefore only
    # rendered) when requested.
    demo_bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
                       arguments=["/demo_camera@sensor_msgs/msg/Image[gz.msgs.Image"],
                       parameters=[{"use_sim_time": True}],
                       condition=IfCondition(LaunchConfiguration("demo_camera")))

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true",
                              description="Run gz sim server only (offscreen rendering for the camera)"),
        DeclareLaunchArgument("demo_camera", default_value="false",
                              description="Bridge the oblique demo camera to /demo_camera"),
        set_res, gz_headless, gz_gui, rsp, spawn, bridge, cam_tf, cam_optical_tf,
        demo_bridge, after_spawn, after_jsb,
    ])
