"""One command for the whole demo: Gazebo cafe + Nav2 + RViz + butler node."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    os.environ['TURTLEBOT3_MODEL'] = 'burger'

    cafe_dir = get_package_share_directory('cafe_butler')
    nav2_dir = get_package_share_directory('nav2_bringup')
    tb3_nav_dir = get_package_share_directory('turtlebot3_navigation2')

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(cafe_dir, 'launch', 'cafe_world.launch.py')))

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': os.path.join(cafe_dir, 'maps', 'cafe.yaml'),
            'params_file': os.path.join(cafe_dir, 'config', 'nav2_params.yaml'),
            'use_sim_time': 'True',
            'autostart': 'True',
            'use_composition': 'False',
        }.items())

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'rviz_launch.py')))

    butler = Node(
        package='cafe_butler',
        executable='butler_node',
        name='butler_node',
        output='screen',
        parameters=[os.path.join(cafe_dir, 'config', 'cafe.yaml'), {'use_sim_time': True}])

    # give Gazebo a few seconds to spawn the robot before Nav2 and the butler start
    return LaunchDescription([
        world,
        TimerAction(period=5.0, actions=[navigation, rviz]),
        TimerAction(period=10.0, actions=[butler]),
    ])
