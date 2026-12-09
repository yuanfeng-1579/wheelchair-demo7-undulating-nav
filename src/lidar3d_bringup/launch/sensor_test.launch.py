"""Generate independent collision world and launch a full-lattice ray sensor."""
import json,math,os,uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from datetime import datetime,timezone
import yaml
from ament_index_python.packages import get_package_share_directory,get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,OpaqueFunction,SetEnvironmentVariable,RegisterEventHandler,EmitEvent
from launch.conditions import IfCondition,UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from lidar3d_sim.scene import make_world, select_cleared_start, with_physics_pacing

def setup(context):
    def arg(n):return LaunchConfiguration(n).perform(context)
    sim=Path(get_package_share_directory('lidar3d_sim'));viz=Path(get_package_share_directory('lidar3d_visualization'))
    config=yaml.safe_load((sim/'config/standard_lidar.yaml').read_text())
    config['vertical_samples']=int(arg('lines'));config['range_noise_stddev_m']=float(arg('sigma'))
    backend = arg('backend')
    gpu_renderer = arg('gpu_renderer')
    if backend not in ('cpu', 'gpu') or gpu_renderer not in ('auto', 'nvidia'):
        raise ValueError('backend must be cpu or gpu, gpu_renderer must be auto or nvidia')
    config['sensor_type'] = 'gpu_ray' if backend == 'gpu' else 'ray'
    config['scan_profile'] = arg('scan_profile')
    render_env = {}
    if backend == 'gpu':
        render_env['LIBGL_ALWAYS_SOFTWARE'] = '0'
        if gpu_renderer == 'nvidia':
            render_env.update(__NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia')
    seed=int(arg('seed'))
    if not 0<=seed<2**31:raise ValueError('seed must be in [0,2**31)')
    world=arg('world')
    factory = arg('factory').lower() == 'true'
    moving = arg('moving').lower() == 'true'
    clear_start = select_cleared_start(arg('cleared_start'), arg('scene'), world, factory, moving)
    speed = float(arg('startup_motion_speed'))
    if not math.isfinite(speed) or not 0 <= speed <= 1 or (speed and not clear_start):
        raise ValueError('startup_motion_speed requires a controlled cleared-start scene, 0..1 m/s')
    moving = moving or speed > 0
    pacing = arg('physics_pacing')
    if pacing != 'standard' and (world or moving or factory):
        raise ValueError('nonstandard physics pacing is only for generated static sensor worlds')
    config = with_physics_pacing(config, pacing)
    if not world:
        root=Path(os.environ.get('LIDAR3D_WS',os.getcwd()))
        run=root/'results/sensor_demo'/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8])
        text,truth=make_world(config,arg('scene'),
                             {k:float(arg(k)) for k in ('distance','length','width','height','depth','lateral')},
                             clear_start=clear_start)
        if speed:
            tree = ET.fromstring(text)
            model = tree.find('.//model[@name="lidar3d_static_sensor"]')
            motion = ET.SubElement(model,'plugin',name='independent_test_motion',
                                   filename='liblidar3d_test_motion.so')
            ET.SubElement(motion,'speed').text = str(speed)
            ET.SubElement(motion,'start_delay_s').text = '1.2'
            ET.SubElement(model.find('.//plugin[@name="lidar3d_ray_bridge"]'),
                          'publish_world_pose').text = 'true'
            ET.indent(tree,space='  ')
            text = '<?xml version="1.0"?>\n' + ET.tostring(tree,encoding='unicode')+'\n'
            truth['test_motion'] = {'speed_m_s':speed,'start_delay_s':1.2}
        run.mkdir(parents=True,exist_ok=False)
        world=str(run/'world.sdf');Path(world).write_text(text)
        (run/'ground_truth.json').write_text(json.dumps(truth,indent=2))
        (run/'seed.json').write_text(json.dumps({'gazebo_seed':seed}))
    world=str(Path(world).resolve(strict=True))
    remaps=[('/clock','/lidar3d/clock'),('/tf','/lidar3d/tf'),('/tf_static','/lidar3d/tf_static')]
    server=ExecuteProcess(cmd=['gzserver','--verbose',world,'--seed='+str(seed),'-s','libgazebo_ros_init.so',
        *(['-s','libgazebo_ros_factory.so'] if factory else []),'--ros-args','--remap','__ns:=/lidar3d','--remap','/clock:=/lidar3d/clock','--'],additional_env=render_env,output='screen')
    health=Node(package='lidar3d_bringup',executable='health.py',namespace='lidar3d',name='health',
        parameters=[{'use_sim_time':True,'expect_sensor':True,'fusion_mode':arg('fusion_mode')}],remappings=remaps,output='screen')
    def fixed(name,parent,child,z,condition=None):
        return Node(package='tf2_ros',executable='static_transform_publisher',namespace='lidar3d',name=name,
            arguments=['--x','0','--y','0','--z',str(z),'--roll','0','--pitch','0','--yaw','0','--frame-id',parent,'--child-frame-id',child],
            parameters=[{'use_sim_time':True}],remappings=remaps,output='screen',condition=condition)
    stop=[RegisterEventHandler(OnProcessExit(target_action=p,on_exit=[EmitEvent(event=Shutdown(reason='Required sensor process exited'))])) for p in (server,health)]
    return [SetEnvironmentVariable('GAZEBO_PLUGIN_PATH',str(Path(get_package_prefix('lidar3d_sim'))/'lib')+os.pathsep+os.environ.get('GAZEBO_PLUGIN_PATH','')),
        *stop,server,ExecuteProcess(cmd=['gzclient','--verbose'],condition=UnlessCondition(LaunchConfiguration('headless')),output='screen'),
        health,*([] if moving else [fixed('world_to_base','lidar3d/world','lidar3d/base',0)]),fixed('base_to_lidar','lidar3d/base','lidar3d/lidar',.6),
        Node(package='rviz2',executable='rviz2',namespace='lidar3d',name='rviz',arguments=['-d',str(viz/'rviz/lidar3d.rviz')],
             parameters=[{'use_sim_time':True}],remappings=remaps+[('/lidar3d/detection_markers','/lidar3d/detection_markers_three')] if arg('fusion_mode')=='three' else remaps,condition=IfCondition(LaunchConfiguration('rviz')),output='screen')]

def generate_launch_description():
    defaults={'headless':'false','rviz':'true','world':'','lines':'128','sigma':'0.01','seed':'7','scene':'stone',
              'cleared_start':'false','startup_motion_speed':'0','backend':'cpu','gpu_renderer':'auto','physics_pacing':'standard','scan_profile':'uniform','factory':'false','moving':'false','fusion_mode':'single','distance':'1.0','length':'0.1','width':'0.1','height':'0.05','depth':'0.05','lateral':'0.0'}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=setup)])
