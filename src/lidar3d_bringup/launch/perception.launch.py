from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('fusion_mode',default_value='single'),
        DeclareLaunchArgument('nearfield_enabled',default_value='true'),
        DeclareLaunchArgument('detection_tuning',default_value='false'),
        DeclareLaunchArgument('publish_local_planes',default_value='true'),
        DeclareLaunchArgument('simulation_cleared_start',default_value='false'),Node(package='lidar3d_perception',executable='perception_node.py',name='geometric_perception',namespace='lidar3d',
        parameters=[{'use_sim_time':True,'detection_tuning':ParameterValue(LaunchConfiguration('detection_tuning'),value_type=bool),'publish_local_planes':ParameterValue(LaunchConfiguration('publish_local_planes'),value_type=bool),'nearfield_enabled':ParameterValue(LaunchConfiguration('nearfield_enabled'),value_type=bool),'simulation_cleared_start':ParameterValue(LaunchConfiguration('simulation_cleared_start'),value_type=bool),'fusion_mode':LaunchConfiguration('fusion_mode'),'config_file':str(Path(get_package_share_directory('lidar3d_perception'))/'config/perception.yaml')}],
        remappings=[('/clock','/lidar3d/clock'),('/tf','/lidar3d/tf'),('/tf_static','/lidar3d/tf_static')],output='screen')])
