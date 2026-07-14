from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction, RegisterEventHandler, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription, GroupAction, RegisterEventHandler, DeclareLaunchArgument, TimerAction
import os
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
    pkg_share = FindPackageShare(package='mobile_robot_sim').find('mobile_robot_sim')
    default_model_path = os.path.join(pkg_share, 'urdf', 'Robot_Body_URDF.urdf')
    robot_controllers = PathJoinSubstitution([pkg_share, 'config', 'joint_controllers.yaml'])
    world_file_path = os.path.join(pkg_share, 'world', 'my_world.sdf')
    
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', default_model_path]), 'use_sim_time': True}]
    )
    
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ]),
        launch_arguments={'gz_args': f'-r -v 4 {world_file_path}'}.items()
    )
    
    bridge_gz = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            # General
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Gazebo_Control
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/scan1@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/scan2@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        remappings=[
            ('/world/my_world/model/Robot_Body_URDF/joint_state', 'joint_states'),
        ],
        output='screen'
    )
    
    node_gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'Robot_Body_URDF',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.04',
            '-R', '0.0',
            '-P', '0.0',
            '-Y', '0.0'
        ],
        parameters=[{"use_sim_time": True}]
    )
    
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )
    
    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller"],
    )
    
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': Command(['xacro ', default_model_path])},
            robot_controllers,
            {"use_sim_time": True}
        ],
        output='screen',
    )

    # [CHANGED] Node بتاع الـ waypoints - بيبعت أوامر الحركة على /waypoint_cmd
    # مش بيبعت على /cmd_vel مباشرة - obstacle_avoidance هو اللي بيبعت على /cmd_vel
    waypoints_control_node = Node(
        package='mobile_robot_sim',
        executable='waypoints_control.py',
        output='screen',
    )

    # [CHANGED] Node بتاع تجنب العوائق - شغال طول الوقت
    # بيستقبل من /waypoint_cmd ويبعت على /cmd_vel
    # بيستقبل Start/Stop من /robot_active
    obstacle_avoidance_node = Node(
        package='mobile_robot_sim',
        executable='obstacle_avoidance.py',
        output='screen',
    )
    # ضيف ده بعد diff_drive_controller_spawner
    screw_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["screw_controller"],
    )
    
    barrier_spawner = Node(
        package='mobile_robot_sim',
        executable='barrier_spawner.py',
        name='barrier_spawner',
        output='screen',
    )
    start_stop_node = Node(
        package='mobile_robot_sim',
        executable='start_stop_node.py',
        output='screen', )
        
    return LaunchDescription([
        gazebo,
        bridge_gz,
        node_gz_spawn_entity,
        robot_state_publisher_node,
        control_node,
        joint_state_broadcaster_spawner,
        diff_drive_controller_spawner,
        screw_controller_spawner,
        waypoints_control_node,
        obstacle_avoidance_node,
        barrier_spawner,
        start_stop_node,
    ])

