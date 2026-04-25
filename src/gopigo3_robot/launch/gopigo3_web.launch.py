from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gopigo3_robot',
            executable='gopigo3_controller',
            name='gopigo3_controller',
            output='screen'
        )
    ])