"""Bring up everything for the makeup robot (adapted from lab 5 lab5_bringup.launch.py).

  ros2 launch makeup_robot makeup_bringup.launch.py                 # full routine
  ros2 launch makeup_robot makeup_bringup.launch.py dry_run:=true   # plan + RViz only
  ros2 launch makeup_robot makeup_bringup.launch.py run_routine:=false  # sensors only,
                                                                        # for measuring

Start the UR driver first (same as in lab), then this.
"""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ur_type = LaunchConfiguration('ur_type')
    launch_rviz = LaunchConfiguration('launch_rviz')
    run_routine = LaunchConfiguration('run_routine')
    dry_run = LaunchConfiguration('dry_run')

    makeup_share = get_package_share_directory('makeup_robot')

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={
            'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '1920x1080x30',
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_camera')),
    )

    aruco = Node(
        condition=IfCondition(LaunchConfiguration('use_aruco')),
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

    face_geometry = Node(package='makeup_robot', executable='face_geometry', output='screen',
                         parameters=[{'look_mode': LaunchConfiguration('look_mode')}])

    look_server = Node(package='makeup_robot', executable='look_server', output='screen',
                       parameters=[{'port': 8080}])

    # Closed-loop blush: only started when robot.yaml has coverage: enabled: true
    # (a crash here would shut the whole launch down, so it stays off until wanted).
    with open(os.path.join(makeup_share, 'config', 'robot.yaml'), encoding='utf-8') as f:
        coverage_on = bool((yaml.safe_load(f).get('coverage') or {}).get('enabled', False))
    coverage_monitor = Node(package='makeup_robot', executable='coverage_monitor', output='screen')

    # Makeup tray from ArUco tags 14/15 (+ brush-present tag 16); runs with the ArUco node.
    tray_frame = Node(package='makeup_robot', executable='tray_frame', output='screen',
                      condition=IfCondition(LaunchConfiguration('use_aruco')))

    job_queue = Node(
        package='makeup_robot',
        executable='job_queue',
        parameters=[{'dry_run': ParameterValue(dry_run, value_type=bool),
                     'planner': LaunchConfiguration('planner'),
                     'test': LaunchConfiguration('test'),
                     'pickup': ParameterValue(LaunchConfiguration('pickup'), value_type=str),
                     'gripper_pause': ParameterValue(LaunchConfiguration('gripper_pause'), value_type=str),
                     'force_strokes': ParameterValue(LaunchConfiguration('force_strokes'), value_type=str),
                     'demo': ParameterValue(LaunchConfiguration('demo'), value_type=str),
                     # with the setup check: wait at the start for Enter in go.sh (/makeup/continue)
                     'wait_for_start': ParameterValue(LaunchConfiguration('setup_check'), value_type=str)}],
        condition=IfCondition(run_routine),
        output='screen',
    )

    # Live setup check (team D9 23:13): /setup_image = camera + face, tags, tray targets and reach,
    # green/red. Nothing moves.
    setup_check = Node(package='makeup_robot', executable='setup_check', output='screen',
                       condition=IfCondition(LaunchConfiguration('setup_check')))

    # Same as lab 5: if any node crashes, shut everything down.
    shutdown_on_any_exit = RegisterEventHandler(
        OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason='A launched process exited'))]))

    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur7e'),
        DeclareLaunchArgument('look_mode', default_value='auto',
                              description='auto = classic blush from the face, app = look drawn on the iPad'),
        DeclareLaunchArgument('use_camera', default_value='true',
                              description='Start the RealSense driver (false when playing a bag)'),
        DeclareLaunchArgument('use_aruco', default_value='false',
                              description='Start the ArUco node + tray_frame (tray tags 14/15/16)'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('run_routine', default_value='true',
                              description='Start the job queue (false = sensors + RViz only)'),
        DeclareLaunchArgument('planner', default_value='from_config',
                              description='hybrid | rrt_only (from_config = use robot.yaml)'),
        DeclareLaunchArgument('pickup', default_value='from_config',
                              description='true = grab the brush from the tray first, load it on '
                                          'the blush, paint, put it back (needs use_aruco:=true); '
                                          'from_config = robot.yaml pickup: enabled'),
        DeclareLaunchArgument('force_strokes', default_value='from_config',
                              description='true = blush strokes find the cheek with the wrist force '
                                          'sensor and hold a light force (force_strokes: in '
                                          'robot.yaml); from_config = robot.yaml'),
        DeclareLaunchArgument('demo', default_value='false',
                              description='true = PREFLIGHT check before moving (tray, grab, force '
                                          'sensor, face) and planning failures retried instead of '
                                          'stopping; safety stops unchanged'),
        DeclareLaunchArgument('gripper_pause', default_value='true',
                              description='false = skip the "gripper OPEN?" pause before the grab '
                                          '(scripts/go.sh asks before launching instead)'),
        DeclareLaunchArgument('test', default_value='none',
                              description='pickup = only grab the brush from the tray and put it '
                                          'back (needs use_aruco:=true); none = full routine'),
        DeclareLaunchArgument('setup_check', default_value='false',
                              description='true = live setup check on /setup_image (face, tags, '
                                          'tray targets reachable?); the routine waits for Enter '
                                          'in go.sh (add run_routine:=false for the check alone)'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='Plan strokes and show them in RViz, never touch the face'),
        realsense,
        aruco,
        static_tf,
        moveit,
        obstacles,
        face_geometry,
        look_server,
        *([coverage_monitor] if coverage_on else []),
        tray_frame,
        job_queue,
        setup_check,
        shutdown_on_any_exit,
    ])
