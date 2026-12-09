"""Phase 1 independent scaffold. Sensor/detector will be added in later stages."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    sim=get_package_share_directory('lidar3d_sim')
    bringup=get_package_share_directory('lidar3d_bringup')
    viz=get_package_share_directory('lidar3d_visualization')
    remaps=[('/clock','/lidar3d/clock'),('/tf','/lidar3d/tf'),('/tf_static','/lidar3d/tf_static')]
    server=ExecuteProcess(cmd=['gzserver','--verbose',os.path.join(sim,'worlds','phase1_flat.world'),
        '-s','libgazebo_ros_init.so','--ros-args','--remap','__ns:=/lidar3d','--remap','/clock:=/lidar3d/clock','--'],output='screen')
    health=Node(package='lidar3d_bringup',executable='health.py',namespace='lidar3d',name='health',
        parameters=[os.path.join(bringup,'config','phase1.yaml')],remappings=remaps,output='screen')
    def fixed(name,parent,child,z):
        return Node(package='tf2_ros',executable='static_transform_publisher',namespace='lidar3d',name=name,
            arguments=['--x','0','--y','0','--z',str(z),'--roll','0','--pitch','0','--yaw','0',
                '--frame-id',parent,'--child-frame-id',child],parameters=[{'use_sim_time':True}],remappings=remaps,output='screen')
    shutdowns=[RegisterEventHandler(OnProcessExit(target_action=p,on_exit=[EmitEvent(event=Shutdown(reason='Required phase1 process exited'))])) for p in (server,health)]
    return LaunchDescription([
        DeclareLaunchArgument('headless',default_value='false'),DeclareLaunchArgument('rviz',default_value='true'),
        *shutdowns,server,
        ExecuteProcess(cmd=['gzclient','--verbose'],condition=UnlessCondition(LaunchConfiguration('headless')),output='screen'),
        health,fixed('world_to_base','lidar3d/world','lidar3d/base',0.0),
        fixed('base_to_lidar','lidar3d/base','lidar3d/lidar',0.6),
        Node(package='rviz2',executable='rviz2',namespace='lidar3d',name='rviz',
            arguments=['-d',os.path.join(viz,'rviz','phase1.rviz')],
            parameters=[{'use_sim_time':True}],remappings=remaps,
            condition=IfCondition(LaunchConfiguration('rviz')),output='screen')])
