
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Find the package locations
    pkg = get_package_share_directory('mecanum_nav')
    gazebo_pkg = get_package_share_directory('ros_gz_sim')

    # Find the world and robot files
    world = os.path.join(pkg, 'worlds', 'indoor_world.sdf')
    robot = os.path.join(pkg, 'robot_description', 'robot_model.urdf')

    # Read the robot description
    with open(robot, 'r') as file:
        robot_description = file.read()

    # Launch Gazebo with the existing world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world}'
        }.items()
    )

    # Publish the robot's links and joints
    robot_state = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    # Spawn the robot at the original start position
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'indoor_world',
            '-file', robot,
            '-name', 'mecanum_robot',
            '-x', '-5.5',
            '-y', '-5.5',
            '-z', '0.0',
            '-Y', '0'
        ],
        output='screen'
    )

    # Connect Gazebo topics to ROS 2
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/sonar_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/sonar_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    # Start autonomous obstacle avoidance
    navigation = Node(
        package='mecanum_nav',
        executable='obstacle_avoid',
        name='obstacle_avoid',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }]
    )

    # Start robot monitoring
    monitoring = Node(
        package='mecanum_nav',
        executable='print_value',
        name='print_value',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }]
    )

    # Launch all simulation components
    return LaunchDescription([
        gazebo,
        robot_state,
        bridge,

        # Spawn robot after Gazebo starts
        TimerAction(
            period=5.0,
            actions=[spawn_robot]
        ),

        # Start ROS nodes after robot spawning
        TimerAction(
            period=8.0,
            actions=[navigation, monitoring]
        )
    ])
