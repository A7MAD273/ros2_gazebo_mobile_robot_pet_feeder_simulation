from launch import LaunchDescription 
from launch.actions import DeclareLaunchArgument 
from launch.conditions import IfCondition, UnlessCondition 
from launch.substitutions import Command, LaunchConfiguration 
from launch_ros.actions import Node 
from launch_ros.substitutions import FindPackageShare 
from launch_ros.parameter_descriptions import ParameterValue # تم إضافة هذا السطر
import os 

def generate_launch_description(): 
    pkg_share = FindPackageShare(package='mobile_robot_sim').find('mobile_robot_sim') 
    default_model_path = os.path.join(pkg_share, 'urdf', 'Robot_Body_URDF.urdf') 
    default_rviz_config_path = os.path.join(pkg_share, 'rviz', 'config.rviz') 

    # تغليف الأوامر داخل ParameterValue
    robot_description_content = ParameterValue(Command(['xacro ', LaunchConfiguration('model')]), value_type=str)
    default_robot_description_content = ParameterValue(Command(['xacro ', default_model_path]), value_type=str)

    robot_state_publisher_node = Node( 
        package='robot_state_publisher', 
        executable='robot_state_publisher', 
        parameters=[{'robot_description': robot_description_content}] # تم التعديل هنا
    ) 

    joint_state_publisher_node = Node( 
        package='joint_state_publisher', 
        executable='joint_state_publisher', 
        name='joint_state_publisher', 
        parameters=[{'robot_description': default_robot_description_content}], # تم التعديل هنا
        condition=UnlessCondition(LaunchConfiguration('gui')) 
    ) 

    joint_state_publisher_gui_node = Node( 
        package='joint_state_publisher_gui', 
        executable='joint_state_publisher_gui', 
        name='joint_state_publisher_gui', 
        condition=IfCondition(LaunchConfiguration('gui')) 
    ) 

    rviz_node = Node( 
        package='rviz2', 
        executable='rviz2', 
        name='rviz2', 
        output='screen', 
        arguments=['-d', LaunchConfiguration('rvizconfig')], 
    ) 

    return LaunchDescription([ 
        DeclareLaunchArgument(
            name='gui', 
            default_value='True', 
            description='Flag to enable joint_state_publisher_gui'
        ), 
        DeclareLaunchArgument(
            name='model', 
            default_value=default_model_path, 
            description='Absolute path to robot model file'
        ), 
        DeclareLaunchArgument(
            name='rvizconfig', 
            default_value=default_rviz_config_path, 
            description='Absolute path to rviz config file'
        ), 
        joint_state_publisher_node, 
        joint_state_publisher_gui_node, 
        robot_state_publisher_node, 
        rviz_node 
    ])
