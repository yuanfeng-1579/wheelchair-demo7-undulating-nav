"""Launch independent sensor and perception with a shared scene clearance policy."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from lidar3d_sim.scene import select_cleared_start, validate_cleared_start_distance


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    scene, world = arg('scene'), arg('world')
    clear = select_cleared_start(arg('cleared_start'), scene, world,
                                 arg('factory').lower() == 'true',
                                 arg('moving').lower() == 'true')
    if clear:
        validate_cleared_start_distance(scene, float(arg('distance')))
    enabled = str(clear).lower()
    base = Path(get_package_share_directory('lidar3d_bringup')) / 'launch'
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base/'sensor_test.launch.py')),
                                 launch_arguments={'cleared_start': enabled}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base/'perception.launch.py')),
                                 launch_arguments={'simulation_cleared_start': enabled}.items(),
                                 condition=IfCondition(LaunchConfiguration('perception'))),
    ]


def generate_launch_description():
    defaults = {'perception': 'true', 'cleared_start': 'auto', 'world': '', 'scene': 'stone',
                'factory': 'false', 'moving': 'false', 'distance': '1.0'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k,v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
