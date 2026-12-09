import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def spawner(name):
    return Node(package='controller_manager', executable='spawner',
                arguments=[name, '--controller-manager', '/controller_manager'])


def generate_launch_description():
    description_share = get_package_share_directory('arm_description')
    gazebo_share = get_package_share_directory('arm_gazebo')

    xacro_file = os.path.join(description_share, 'urdf', 'arm.urdf.xacro')
    controllers = os.path.join(gazebo_share, 'config', 'controllers.yaml')
    world = os.path.join(gazebo_share, 'worlds', 'arm_world.sdf')

    description = ParameterValue(
        Command(['xacro ', xacro_file, ' sim:=true controllers_file:=', controllers,
                 ' lab:=', LaunchConfiguration('lab')]),
        value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + world}.items())

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': description, 'use_sim_time': True}])

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'])

    spawn_robot = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'arm'])

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(description_share, 'rviz', 'arm.rviz')],
        parameters=[{'use_sim_time': True}])

    joint_states = spawner('joint_state_broadcaster')
    arm = spawner('arm_controller')
    gripper = spawner('gripper_controller')

    return LaunchDescription([
        DeclareLaunchArgument('lab', default_value='1', description='1 or 3, arm dimensions'),
        gazebo,
        clock_bridge,
        state_publisher,
        spawn_robot,
        rviz,
        # Start the controllers one after another once the robot exists
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[joint_states])),
        RegisterEventHandler(OnProcessExit(target_action=joint_states, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[gripper])),
    ])
