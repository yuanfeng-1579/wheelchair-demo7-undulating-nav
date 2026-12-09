"""Independent mutable trial terrain, never starts the old navigation demo."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    base=Path(get_package_share_directory('lidar3d_bringup'))/'launch'
    return LaunchDescription([DeclareLaunchArgument('headless',default_value='true'),DeclareLaunchArgument('rviz',default_value='false'),
        DeclareLaunchArgument('seed',default_value='17001'),DeclareLaunchArgument('sigma',default_value='.01'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base/'sensor_test.launch.py')),launch_arguments={'scene':'void','factory':'true'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base/'perception.launch.py')))])
