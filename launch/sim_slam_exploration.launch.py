#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bvp_share = get_package_share_directory('bvp_navigation')
    slam_share = get_package_share_directory('slam_toolbox')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    use_gui = LaunchConfiguration('use_gui')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    slam_params_file = LaunchConfiguration('slam_params_file')
    laplace_params_file = LaunchConfiguration('laplace_params_file')
    turtlebot3_model = LaunchConfiguration('turtlebot3_model')
    models_dir = LaunchConfiguration('models_dir')
    world = LaunchConfiguration('world')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock (Gazebo).'
    )

    declare_models_dir = DeclareLaunchArgument(
        'models_dir',
        default_value='/home/david/doutorado_ws/src/models',
        description='Directory containing generated map models and worlds.'
    )

    declare_world = DeclareLaunchArgument(
        'world',
        default_value='/home/david/doutorado_ws/src/models/teste.world',
        description='Absolute path to Gazebo world file.'
    )

    declare_x_pose = DeclareLaunchArgument(
        'x_pose',
        default_value='0.0',
        description='Initial robot x position in Gazebo.'
    )

    declare_y_pose = DeclareLaunchArgument(
        'y_pose',
        default_value='0.0',
        description='Initial robot y position in Gazebo.'
    )

    declare_use_gui = DeclareLaunchArgument(
        'use_gui',
        default_value='true',
        description='Start Gazebo client (GUI).'
    )

    declare_turtlebot3_model = DeclareLaunchArgument(
        'turtlebot3_model',
        default_value='burger',
        description='TurtleBot3 model: burger, waffle, or waffle_pi.'
    )

    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Start RViz2 with a predefined config.'
    )

    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value='/home/david/doutorado_ws/src/.rviz2/base_full.rviz',
        description='Absolute path to the RViz2 config file.'
    )

    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(slam_share, 'config', 'mapper_params_online_async.yaml'),
        description='SLAM Toolbox parameter file for async mapping.'
    )

    declare_laplace_params = DeclareLaunchArgument(
        'laplace_params_file',
        default_value=os.path.join(bvp_share, 'config', 'HSP.yaml'),
        description='Parameter file for bvp_navigation exploration node.'
    )

    set_tb3_model_env = SetEnvironmentVariable(
        name='TURTLEBOT3_MODEL',
        value=turtlebot3_model,
    )

    set_gazebo_model_path_env = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[
            models_dir,
            ':',
            '/home/david/doutorado_ws/src/model_editor_models',
            ':',
            os.path.expanduser('~/.gazebo/models'),
            ':',
            EnvironmentVariable('GAZEBO_MODEL_PATH', default_value=''),
        ],
    )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(use_gui)
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_share, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    spawn_turtlebot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_share, 'launch', 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
        }.items()
    )

    slam_async = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items()
    )

    exploration_node = Node(
        package='bvp_navigation',
        executable='exploration',
        name='exploration_BVP',
        output='screen',
        parameters=[
            laplace_params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    # Delay exploration startup to reduce transient TF/map initialization warnings.
    delayed_exploration = TimerAction(
        period=4.0,
        actions=[exploration_node],
    )

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_x_pose,
        declare_y_pose,
        declare_use_gui,
        declare_turtlebot3_model,
        declare_models_dir,
        declare_world,
        declare_use_rviz,
        declare_rviz_config,
        declare_slam_params,
        declare_laplace_params,
        set_tb3_model_env,
        set_gazebo_model_path_env,
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_turtlebot,
        slam_async,
        delayed_exploration,
        rviz2_node,
    ])
