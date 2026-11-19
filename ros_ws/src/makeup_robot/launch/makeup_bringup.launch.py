"""Bring up everything for the makeup robot (adapted from lab 5 lab5_bringup.launch.py).

  ros2 launch makeup_robot makeup_bringup.launch.py                 # full routine
  ros2 launch makeup_robot makeup_bringup.launch.py dry_run:=true   # plan + RViz only
  ros2 launch makeup_robot makeup_bringup.launch.py run_routine:=false  # sensors only,
                                                                        # for measuring
  ros2 launch makeup_robot makeup_bringup.launch.py cheek_source:=tag   # skip MediaPipe

Start the UR driver first (same as in lab), then this.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ur_type = LaunchConfiguration('ur_type')
    launch_rviz = LaunchConfiguration('launch_rviz')
    run_routine = LaunchConfiguration('run_routine')
    dry_run = LaunchConfiguration('dry_run')
    cheek_source = LaunchConfiguration('cheek_source')

    makeup_share = get_package_share_directory('makeup_robot')

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={
            'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '1920x1080x30',
            # depth re-projected onto the color image, pixel for pixel, so a
            # MediaPipe landmark's pixel gives its depth directly
            'align_depth.enable': 'true',
        }.items(),
    )

    aruco = Node(
        package='ros2_aruco',
        executable='aruco_node',
        name='aruco_node',
        parameters=[os.path.join(get_package_share_directory('ros2_aruco'),
                                 'config', 'aruco_parameters.yaml')],
        output='screen',
    )

    static_tf = Node(package='makeup_robot', executable='static_tf', output='screen')

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_moveit_config'), 'launch', 'ur_moveit.launch.py')),
        launch_arguments={'ur_type': ur_type, 'launch_rviz': launch_rviz}.items(),
    )

    obstacles = Node(
        package='makeup_robot',
        executable='planning_scene_obstacles',
        parameters=[{'obstacles_config': os.path.join(makeup_share, 'config', 'obstacles.yaml')}],
        output='screen',
    )

    face_landmarks = Node(
        package='makeup_robot',
        executable='face_landmarks',
        condition=UnlessCondition(PythonExpression(["'", cheek_source, "' == 'tag'"])),
        output='screen',
    )

    face_geometry = Node(
        package='makeup_robot',
        executable='face_geometry',
        parameters=[{'cheek_source': cheek_source}],
        output='screen',
    )

    job_queue = Node(
        package='makeup_robot',
        executable='job_queue',
        parameters=[{'dry_run': ParameterValue(dry_run, value_type=bool)}],
        condition=IfCondition(run_routine),
        output='screen',
    )

    # Same as lab 5: if any node crashes, shut everything down.
    shutdown_on_any_exit = RegisterEventHandler(
        OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason='A launched process exited'))]))

    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur7e'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('run_routine', default_value='true',
                              description='Start the job queue (false = sensors + RViz only)'),
        DeclareLaunchArgument('cheek_source', default_value='auto',
                              description='landmarks (MediaPipe), tag, or auto (landmarks, '
                                          'falling back to the tag)'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='Plan strokes and show them in RViz, never touch the face'),
        realsense,
        aruco,
        static_tf,
        moveit,
        obstacles,
        face_landmarks,
        face_geometry,
        job_queue,
        shutdown_on_any_exit,
    ])
