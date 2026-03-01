from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    rviz_config_path = os.path.join(
        get_package_share_directory('object_detection'),
        'rviz',
        'display.rviz'  
    )

    return LaunchDescription([
        Node(
            package='object_detection',
            executable='object_detection',  
            name='object_detection',
            output='screen'
        ),
     
        Node(
            package='object_detection',
            executable='static_transform_publisher',  
            name='static_transform_publisher',
            output='screen'
        ),
     
        Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path]  
    )

    ])
