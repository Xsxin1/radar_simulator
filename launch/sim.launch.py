from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
from launch.substitutions import Command, PathJoinSubstitution


def generate_launch_description():
    package_share = FindPackageShare('class_simulator')
    gazebo_share = FindPackageShare('gazebo_ros')

    world_path = PathJoinSubstitution([package_share, 'worlds', 'my_world.world'])
    model_path = PathJoinSubstitution([package_share, 'models', 'lidar_stand_v2', 'model.sdf'])
    drone_model_path = PathJoinSubstitution([package_share, 'models', 'drone', 'model.sdf'])
    pinywl_model_path = PathJoinSubstitution([package_share, 'models', 'PinyWL', 'model.sdf'])
    rmua19_model_path = PathJoinSubstitution([package_share, 'models', 'rmua19_standard_robot', 'model.sdf'])
    model_search_path = PathJoinSubstitution([package_share, 'models'])
    world_model_search_path = PathJoinSubstitution([package_share, 'worlds'])
    plugin_path = PathJoinSubstitution([
        FindPackagePrefix('class_simulator'),
        'lib',
        'class_simulator',
    ])
    robot_description_path = PathJoinSubstitution([package_share, 'urdf', 'lidar_stand_v2.urdf.xacro'])
    robot_description = Command(['xacro ', robot_description_path])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo_share, 'launch', 'gazebo.launch.py'])
        ),
        launch_arguments={'world': world_path, 'verbose': 'true'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_lidar = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            PathJoinSubstitution([
                FindPackagePrefix('gazebo_ros'),
                'lib',
                'gazebo_ros',
                'spawn_entity.py',
            ]),
            '-file', model_path,
            '-entity', 'lidar_stand_v2',
            # '-x', '15',
            # '-y', '0',
            # '-z', '2.52',
            '-x', '14.7',
            '-y', '1.18',
            '-z', '2.52',
            '-R', '0',
            '-P', '0',
            '-Y', '3.14',
        ],
        output='screen',
    )

    spawn_drone = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            PathJoinSubstitution([
                FindPackagePrefix('gazebo_ros'),
                'lib',
                'gazebo_ros',
                'spawn_entity.py',
            ]),
            '-file', drone_model_path,
            '-entity', 'drone',
            '-x', '-12.6',
            '-y', '5.6',
            '-z', '1.0',
            '-R', '0',
            '-P', '0',
            '-Y', '0',
        ],
        output='screen',
    )

    spawn_pinywl = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            PathJoinSubstitution([
                FindPackagePrefix('gazebo_ros'),
                'lib',
                'gazebo_ros',
                'spawn_entity.py',
            ]),
            '-file', pinywl_model_path,
            '-entity', 'PinyWL',
            '-x', '0',
            '-y', '0',
            '-z', '0.5',
            '-R', '0',
            '-P', '0',
            '-Y', '0',
        ],
        output='screen',
    )

    spawn_rmua19 = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            PathJoinSubstitution([
                FindPackagePrefix('gazebo_ros'),
                'lib',
                'gazebo_ros',
                'spawn_entity.py',
            ]),
            '-file', rmua19_model_path,
            '-entity', 'rmua19_standard_robot',
            '-x', '2',
            '-y', '0',
            '-z', '0.2',
            '-R', '0',
            '-P', '0',
            '-Y', '0',
        ],
        output='screen',
    )

    drone_keyboard_teleop = Node(
        package='class_simulator',
        executable='drone_keyboard_teleop.py',
        name='drone_keyboard_teleop',
        output='screen',
    )

    rmua19_keyboard_teleop = Node(
        package='class_simulator',
        executable='rmua19_keyboard_teleop.py',
        name='rmua19_keyboard_teleop',
        output='screen',
    )

    laser_detector_glow_gui = Node(
        package='class_simulator',
        executable='laser_detector_glow_gui.py',
        name='laser_detector_glow_gui',
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution([package_share, 'config', 'simulator.rviz'])],
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            [model_search_path, ':', world_model_search_path],
        ),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugin_path),
        gazebo,
        # robot_state_publisher,
        spawn_lidar,
        spawn_drone,
        # spawn_pinywl,
        spawn_rmua19,
        drone_keyboard_teleop,
        laser_detector_glow_gui,
        # rmua19_keyboard_teleop,
        # rviz,
    ])
