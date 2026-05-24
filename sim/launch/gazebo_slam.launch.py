import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('sdf_slam')
    
    # We assume TurtleBot3 packages are installed for simulation
    # If not, the user needs to provide their own robot model
    tb3_model = os.environ.get('TURTLEBOT3_MODEL', 'waffle_pi')
    
    world = os.path.join(pkg_dir, 'sim', 'worlds', 'sdf_slam_test.world')
    config = os.path.join(pkg_dir, 'config', 'slam_params.yaml')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch'), '/gazebo.launch.py']),
        launch_arguments={'world': world}.items(),
    )

    # Spawn turtlebot3 (requires turtlebot3_gazebo)
    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch', 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': '0.0',
            'y_pose': '-3.0'
        }.items()
    )

    slam_node = Node(
        package='sdf_slam',
        executable='slam_node',
        name='slam_node',
        output='screen',
        parameters=[config]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        # arguments=['-d', os.path.join(pkg_dir, 'config', 'slam.rviz')]
    )

    return LaunchDescription([
        gazebo,
        spawn_turtlebot_cmd,
        slam_node,
        rviz_node
    ])
