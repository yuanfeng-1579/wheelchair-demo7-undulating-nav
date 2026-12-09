"""Original Demo3 room and physical base with an optional independent terrain layer."""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid
import xml.etree.ElementTree as ET

import yaml
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration
from lidar3d_sim.demo3_room import (
    DEFAULT_PERFORMANCE, DEFAULT_SCENE, REGIONAL_ROUTES, REGIONAL_SCENES, build_room,
    configure_performance, demo6_rviz_config, desktop_render_env, desktop_views, navigation_parameters, robot_with_lidar, scene_spawn, scene_truth,
)


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID','0') in ('0','42'):
        raise RuntimeError('Start from scripts/run_demo3_fusion.sh for an isolated simulation.')
    share=Path(get_package_share_directory('lidar3d_bringup'))
    assets=share/'demo3_assets'
    workspace=Path(os.environ['LIDAR3D_WS'])
    case=arg('scene')
    region=arg('region')
    performance=arg('performance_profile')
    spawn=scene_spawn(case,region)
    terrain=arg('terrain_enabled').lower()=='true'
    views = desktop_views(arg('headless').lower() == 'true', arg('view'))
    desktop_gl = desktop_render_env(arg('renderer')) if views else {}
    if views:
        print(f'DEMO3_VIEW {", ".join(views)} {desktop_gl}', flush=True)
    output=workspace/'results/demo3_fusion'/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+
                                            '_'+uuid.uuid4().hex[:8])
    output.mkdir(parents=True)
    for name in ('indoor.yaml','indoor.pgm'):
        shutil.copyfile(assets/name,output/name)
    world=output/'room.sdf'
    room=ET.fromstring(build_room(assets/'indoor_static.sdf',case,output/'meshes'))
    original=yaml.safe_load((assets/'nav2_params_demo3_amcl.yaml').read_text())
    params=navigation_parameters(original,use_terrain=terrain,align_goal_heading=case in REGIONAL_SCENES,
                                 cruise_speed=.60 if case==DEFAULT_SCENE else None)
    x,y,z,yaw=spawn
    if region:
        params['amcl']['ros__parameters']['initial_pose']=dict(x=x,y=y,z=0.,yaw=yaw)
    # Keep the relative YAML/image paths ASCII while running inside the new workspace.
    params['map_server']['ros__parameters']['yaml_filename']=str((output/'indoor.yaml').relative_to(workspace))
    params_file=output/'nav2.yaml'
    params_file.write_text(yaml.safe_dump(params,sort_keys=False))
    lidar_share=Path(get_package_share_directory('lidar3d_sim'))
    lidar_config=yaml.safe_load((lidar_share/'config/standard_lidar.yaml').read_text())
    lidar_config=configure_performance(room,lidar_config,performance)
    lidar_config['scan_profile']=arg('scan_profile')
    robot=robot_with_lidar(xacro.process_file(str(assets/'diffbot.urdf.xacro')).toxml(),lidar_config)
    urdf_file=output/'diffbot.urdf'
    urdf_file.write_text(robot)
    converted=subprocess.run(['gz','sdf','-p',str(urdf_file)],cwd=workspace,
                             check=True,capture_output=True,text=True,timeout=15.)
    (output/'urdf_conversion.log').write_text(converted.stderr)
    model_doc=ET.fromstring(converted.stdout)
    model=model_doc.find('model')
    ET.SubElement(model,'pose').text=f'{x} {y} {z} 0 0 {yaw}'
    sensor=model.find('link[@name="base_footprint"]/sensor[@name="room_lidar3d"]')
    if sensor is None:
        raise RuntimeError('Converted base_footprint is missing the 3D collision-ray sensor')
    # URDF fixed-joint lumping overwrites a sensor's local pose from the extension.
    sensor.find('pose').text='.12 0 .60 0 0 0'
    room.set('version',model_doc.get('version'))
    room.find('world').append(model)
    ET.indent(room)
    world.write_text(ET.tostring(room,encoding='unicode'))
    (output/'trial.json').write_text(json.dumps(dict(scene=case,region=region,terrain_enabled=terrain,
        truth=scene_truth(case),spawn=spawn,lidar=lidar_config,performance_profile=performance,
        views=views, renderer_env=desktop_gl,
        cruise_speed_m_s=params['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'],
        goal=REGIONAL_ROUTES[region or 'south'].goal if case in REGIONAL_SCENES else None,
        map_sha256=hashlib.sha256((output/'indoor.pgm').read_bytes()).hexdigest()),indent=2))
    print(f'DEMO3_FUSION_RUN {output}',flush=True)

    prefix=Path(get_package_prefix('lidar3d_bringup'))
    version=ET.parse(Path(get_package_share_directory('tf2_ros'))/'package.xml').getroot().findtext('version')
    compat={'LD_PRELOAD':str(prefix/'lib/liblidar3d_demo3_tf2_compat.so')} if version=='0.25.23' else {}
    plugins=str(Path(get_package_prefix('lidar3d_sim'))/'lib')
    sim={'use_sim_time':True}
    gz=ExecuteProcess(cmd=['gzserver','--verbose',str(world),'-s','libgazebo_ros_init.so',
                           '--seed=842001'],cwd=str(workspace),output='screen',
        # Both the 2D and 3D lasers use CPU rays. The server needs no X11 renderer.
        additional_env={'DISPLAY':'', 'XAUTHORITY':'',
                        'GAZEBO_PLUGIN_PATH':plugins+os.pathsep+os.environ.get('GAZEBO_PLUGIN_PATH','')})
    nodes=[
        gz,
        Node(package='robot_state_publisher',executable='robot_state_publisher',output='screen',
             parameters=[sim,{'robot_description':ParameterValue(robot,value_type=str)}]),
        Node(package='lidar3d_bringup',executable='demo2_scan_filter.py',output='screen',
             arguments=['--nav-params',str(params_file)],parameters=[sim],
             remappings=[('/scan','/demo3_fusion/scan_raw'),('/scan_demo2','/scan')]),
        Node(package='lidar3d_perception',executable='perception_node.py',output='screen',
             additional_env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},
             parameters=[sim,{'world_frame':'odom','target_frame':'base_footprint','fusion_mode':'three',
                 'nearfield_enabled':False,'publish_local_planes':False,'detection_tuning':True,
                 'config_file':str(Path(get_package_share_directory('lidar3d_perception'))/'config/perception.yaml')}]),
    ]
    if terrain:
        nodes.append(Node(package='lidar3d_nav_adapter',executable='nav2_risk_cloud_node.py',
            namespace='demo3_fusion',output='screen',parameters=[sim,{
                'target_frame':'base_footprint','terrain_padding_m':.07,'max_horizontal_extent_m':.70,
                'terrain_fixed_frame':'odom','require_stone_height':True,
                'max_stone_height_m':.14,'immediate_stone_height_m':.04,
                'confirm_fused_negative':True,
                'static_structure_map_topic':'/map',
                'input_topics':['/lidar3d/detections_early','/lidar3d/detections_three']}]))
    def node(package, executable, remaps=()):
        return Node(package=package,executable=executable,name=executable,output='screen',
                    parameters=[str(params_file)],cwd=str(workspace),remappings=list(remaps),additional_env=compat)

    def lifecycle(name, children):
        return Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name=name,
                    output='screen',parameters=[sim,dict(autostart=True,node_names=children)])

    nodes.extend([node('nav2_map_server','map_server'), node('nav2_amcl','amcl'),
        lifecycle('lifecycle_manager_localization',['map_server','amcl'])])
    specs=[('nav2_controller','controller_server',[('cmd_vel','cmd_vel_nav')]),
           ('nav2_smoother','smoother_server',[]),('nav2_planner','planner_server',[]),
           ('nav2_behaviors','behavior_server',[('cmd_vel','cmd_vel_nav')]),
           ('nav2_bt_navigator','bt_navigator',[]),('nav2_waypoint_follower','waypoint_follower',[]),
           ('nav2_velocity_smoother','velocity_smoother',
            [('cmd_vel','cmd_vel_nav'),('cmd_vel_smoothed','/demo3_fusion/cmd_vel')])]
    nodes.extend(node(pkg,exe,remaps) for pkg,exe,remaps in specs)
    nodes.append(lifecycle('lifecycle_manager_navigation',[exe for _,exe,_ in specs]))
    if 'gazebo' in views:
        nodes.append(ExecuteProcess(cmd=['gzclient'], output='screen', additional_env=desktop_gl))
    if 'rviz' in views:
        display=demo6_rviz_config(yaml.safe_load((assets/'demo3_navigation.rviz').read_text()),terrain=terrain)
        rviz=output/'fusion.rviz'
        rviz.write_text(yaml.safe_dump(display,sort_keys=False))
        nodes.append(Node(package='rviz2',executable='rviz2',output='screen',parameters=[sim],
                          arguments=['-d',str(rviz)],additional_env=desktop_gl))
    required = RegisterEventHandler(OnProcessExit(
        target_action=gz, on_exit=[EmitEvent(event=Shutdown(reason='Demo3 Gazebo server exited'))]))
    return [required, *nodes]


def generate_launch_description():
    defaults={'scene':DEFAULT_SCENE,'region':'','terrain_enabled':'true','headless':'false',
              'performance_profile':DEFAULT_PERFORMANCE,
              'scan_profile':'focus_2_3m','view':'both','renderer':'auto'}
    return LaunchDescription([DeclareLaunchArgument(name,default_value=value) for name,value in defaults.items()]
                             +[OpaqueFunction(function=setup)])
