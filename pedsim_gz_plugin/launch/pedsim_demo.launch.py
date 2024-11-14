import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution

from launch_ros.actions import Node


def generate_launch_description():
    # Setup project paths
    pkg_project = get_package_share_directory('pedsim_gz_plugin')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pedsim_dir = get_package_share_directory('pedsim_simulator')
    pedsim_config_file = os.path.join(pkg_project, 'config', 'params.yaml')


    pedsim_scene_file = os.path.join(pedsim_dir, 'scenarios', 'tb3_house_demo_crowd.xml')


    # Setup to launch the simulator and Gazebo world
    gz_sim = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
                    launch_arguments={'gz_args': PathJoinSubstitution([
                    pkg_project,
                    'worlds',
                    'empty_world.sdf'
                    ])}.items()
                )

    static_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_publisher',
        output='screen',
        arguments=[
            '0', '0', '0',  # x, y, z translation
            '0', '0', '0', '1',  # x, y, z, w quaternion (identity, no rotation)
            'odom',  # parent frame
            'base_link'  # child frame
        ]
    )

    # Start pedsim simulator
    pedsim_launch_cmd = TimerAction(
        period=1.0, # wait for simulator until launching pedsim
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                pedsim_dir, 'launch', 'simulator_launch.py')),
                launch_arguments={
                'scene_file': pedsim_scene_file,
                'config_file': pedsim_config_file,
                'use_rviz': 'True'}.items()
            )
        ]
    )

    # Setup to launch the simulator and Gazebo world
    spawn_gz_pedsim = TimerAction(
        period=2.0, # wait for simulator until launching pedsim
        actions=[ 
            Node(
                package="pedsim_gz_plugin",
                executable="pedsim_world_generator",
                name="pedsim_world_generator",
                output="both",
            )
        ]
    )

    return LaunchDescription([
        gz_sim,
        spawn_gz_pedsim,
        static_tf_publisher,
        pedsim_launch_cmd,
    ])
