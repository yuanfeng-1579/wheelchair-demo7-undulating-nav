"""Opt-in generated, isolated navigation trial with no external world inputs."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import uuid
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from lidar3d_sim.scene import make_world


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    scene = arg('scene')
    trial = {'flat':('flat',{}), 'insert032':('flat',{}),
             'mixed':('pothole',dict(distance=1.3,length=.30,width=.30)), 'stone':('stone',dict(distance=1.3)),
             'pit':('pothole',dict(distance=1.3,length=.30,width=.30)),
             'stone3':('stone',dict(distance=3.)),
             'pit3':('pothole',dict(distance=3.,length=.30,width=.30)),
             'side':('stone',dict(distance=1.3,lateral=.76)),
             'ordinary':('stone',dict(distance=1.3,height=.35,width=.24,length=.24))}
    if scene not in trial:
        raise ValueError(f'unsupported navigation scene {scene}; choose from {list(trial)}')
    kind, obstacle = trial[scene]
    sim = Path(get_package_share_directory('lidar3d_sim'))
    config = yaml.safe_load((sim/'config/standard_lidar.yaml').read_text())
    use_nav2 = arg('nav2').lower() == 'true'
    pacing = arg('trial_physics_hz')
    config['physics_update_rate_hz'] = (360 if use_nav2 else 480) if pacing == 'auto' else int(pacing)
    if not 200 <= config['physics_update_rate_hz'] <= 480:
        raise ValueError('trial_physics_hz outside [200, 480]')
    text, truth = make_world(config,kind,obstacle,clear_start=True)
    tree = ET.fromstring(text)
    if scene == 'mixed':
        stone_xml, stone_truth = make_world(config,'stone',dict(distance=1.65,lateral=.35),clear_start=True)
        tree.find('world').append(ET.fromstring(stone_xml).find('.//model[@name="stone"]'))
        truth['boxes'].extend(b for b in stone_truth['boxes'] if b['role']=='stone')
    model = tree.find('.//model[@name="lidar3d_static_sensor"]')
    ET.SubElement(model,'plugin',name='isolated_navigation_rig',filename='liblidar3d_navigation_rig.so')
    ET.SubElement(model.find('.//plugin[@name="lidar3d_ray_bridge"]'),
                  'publish_world_pose').text = 'true'
    ET.indent(tree,space='  ')
    root = Path(os.environ['LIDAR3D_WS'])/'results/nav_trial'
    run = root/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8])
    run.mkdir(parents=True)
    world = run/'world.sdf'
    world.write_text('<?xml version="1.0"?>\n'+ET.tostring(tree,encoding='unicode')+'\n')
    truth['near_measured'] = {'resolution_m':.05,'samples_per_cell':4,'range_noise_m':0.,
                              'pose_mode':'kinematic test rig; far and near use collision geometry'}
    (run/'ground_truth.json').write_text(json.dumps(truth,indent=2))
    (run/'trial.json').write_text(json.dumps(dict(scene=scene,seed=int(arg('seed'))),indent=2))
    print(f'NAV_TRIAL_WORLD {run}',flush=True)
    bringup = Path(get_package_share_directory('lidar3d_bringup'))/'launch'
    nav2 = []
    if use_nav2:
        namespace = '/lidar3d/nav_sim'
        remaps = [('/clock','/lidar3d/clock'),('/tf','/lidar3d/tf'),('/tf_static','/lidar3d/tf_static')]
        params = str(bringup.parent/'config/navigation_trial_nav2.yaml')
        nav2 = [
            Node(package='lidar3d_nav_adapter',executable='nav2_risk_cloud_node.py',
                 namespace=namespace,output='screen'),
            Node(package='nav2_planner',executable='planner_server',namespace=namespace,
                 parameters=[params],remappings=remaps,output='screen'),
            Node(package='nav2_controller',executable='controller_server',namespace=namespace,
                 parameters=[params],remappings=remaps+[('cmd_vel','cmd_vel_request')],output='screen'),
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',namespace=namespace,
                 name='lifecycle_manager_navigation', parameters=[{'use_sim_time':True,
                 'autostart':True,'node_names':['planner_server','controller_server']}],
                 remappings=remaps,output='screen'),
        ]
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup/'mode_a.launch.py')),
             launch_arguments=dict(world=str(world),moving='true',headless='true',rviz='false',
                                   fusion_mode='three',seed=arg('seed'),nearfield_enabled='false',
                                   publish_local_planes='false',
                                   factory=str(scene=='insert032').lower()).items()),
        Node(package='lidar3d_nav_adapter',executable='navigation_guard_node.py',output='screen',
             parameters=[{'use_sim_time':True}],remappings=[('/clock','/lidar3d/clock')]),
        *nav2,
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('scene',default_value='flat'),
                              DeclareLaunchArgument('seed',default_value='752100'),
                              DeclareLaunchArgument('trial_physics_hz',default_value='auto'),
                              DeclareLaunchArgument('nav2',default_value='false'),
                              OpaqueFunction(function=setup)])
