from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    frame_id = LaunchConfiguration('frame_id')

    return LaunchDescription([
        DeclareLaunchArgument(
            'frame_id', default_value='map',
            description='Frame the agent_* tfs are published in'),
        Node(
            package='pedsim_visualizer',
            executable='tf_to_agents_node',
            output='screen',
            parameters=[{'frame_id': frame_id}]),
        Node(
            package='pedsim_visualizer',
            executable='pedsim_visualizer_node',
            output='screen',
            parameters=[{'frame_id': frame_id}]),
    ])
