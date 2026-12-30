from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode_arg = DeclareLaunchArgument('mode', default_value='click')
    robot_arg = DeclareLaunchArgument('robot', default_value='turtlebot')
    image_topic_arg = DeclareLaunchArgument('image_topic', default_value='/image_raw')

    controller_node = Node(
        package='cam_teleop',
        executable='controller_node',
        name='cam_teleop_node',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'robot': LaunchConfiguration('robot'),
        }],
        remappings=[('/image_raw', LaunchConfiguration('image_topic'))],
    )

    return LaunchDescription([
        mode_arg,
        robot_arg,
        image_topic_arg,
        controller_node,
    ])
