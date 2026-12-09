"""Launch the isolated 2D/3D navigation stack on the composite road."""

from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import subprocess
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

from lidar3d_sim.demo3_room import configure_performance, desktop_render_env, desktop_views
from lidar3d_sim.undulating_nav_config import undulating_nav2_parameters, undulating_robot_urdf, undulating_rviz_config
from lidar3d_sim.undulating_road import build_undulating_nav_world


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        value = arg(name).lower()
        if value not in ('true', 'false'):
            raise ValueError(f'{name} must be true or false')
        return value == 'true'

    domain = os.environ.get('ROS_DOMAIN_ID')
    master = os.environ.get('GAZEBO_MASTER_URI')
    if (os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
            (domain, master) not in {('85', 'http://127.0.0.1:22653'), ('87', 'http://127.0.0.1:22655')}):
        raise RuntimeError('Use the isolated domain and port in scripts/run_undulating_nav.sh.')
    workspace = Path(os.environ['LIDAR3D_WS'])
    assets = Path(get_package_share_directory('lidar3d_bringup')) / 'demo3_assets'
    profile = arg('performance_profile')
    if profile not in ('desktop', 'fast'):
        raise ValueError('performance_profile must be desktop or fast')
    backend = arg('surface_backend')
    if backend not in ('patchworkpp_local', 'baseline_planar'):
        raise ValueError('only the approved fast Patchwork++ and the frozen baseline are configured')
    physics_only = flag('physics_only')
    hazards = flag('hazards_enabled')
    slopes = flag('enable_slope_filter')
    wall_evidence = flag('wall_ray_evidence') and backend == 'patchworkpp_local'
    views = desktop_views(False, arg('view'))
    if physics_only and (hazards or views):
        raise ValueError('physics_only is a headless, obstacle-free precheck')
    run_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_' + uuid.uuid4().hex[:8]
    output = workspace / 'results/undulating_nav' / run_id
    truth = build_undulating_nav_world(output, hazards=None if hazards else [])
    room = ET.parse(output / 'room.sdf').getroot()
    world = room.find('world')
    physics = ET.SubElement(world, 'physics', name='default', type='ode')
    ET.SubElement(physics, 'max_step_size')
    ET.SubElement(physics, 'real_time_update_rate')
    sensor_file = Path(get_package_share_directory('lidar3d_sim')) / 'config/standard_lidar.yaml'
    lidar = configure_performance(room, yaml.safe_load(sensor_file.read_text()), profile)
    lidar['scan_profile'] = 'focus_2_3m'
    robot = undulating_robot_urdf(xacro.process_file(str(assets / 'diffbot.urdf.xacro')).toxml(), lidar)
    urdf = output / 'diffbot.urdf'
    urdf.write_text(robot)
    conversion = subprocess.run(['gz', 'sdf', '-p', str(urdf)], check=True, capture_output=True,
                                text=True, timeout=20, cwd=workspace)
    (output / 'urdf_conversion.log').write_text(conversion.stderr)
    sdf = ET.fromstring(conversion.stdout)
    model = sdf.find('model')
    spawn_x, spawn_y, spawn_z, yaw = truth['spawn']
    ET.SubElement(model, 'pose').text = f'{spawn_x} {spawn_y} {spawn_z} 0 0 {yaw}'
    sensor = model.find("./link[@name='base_footprint_3d']/sensor[@name='undulating_lidar3d']")
    if sensor is None:
        raise RuntimeError('Gazebo URDF conversion did not retain the independent sensor mount')
    sensor.find('pose').text = '.12 0 .60 0 0 0'
    if physics_only:
        for link in model.findall('link'):
            for mounted in link.findall('sensor'):
                link.remove(mounted)
    world.append(model)
    room.set('version', sdf.get('version'))
    ET.indent(room)
    world_file = output / 'simulation.sdf'
    world_file.write_text(ET.tostring(room, encoding='unicode'))

    original = yaml.safe_load((assets / 'nav2_params_demo3_amcl.yaml').read_text())
    nav = undulating_nav2_parameters(original, (output / 'undulating_road.yaml').relative_to(workspace))
    params_file = output / 'nav2.yaml'
    params_file.write_text(yaml.safe_dump(nav, sort_keys=False))
    promoted = workspace / 'docs/evidence/undulating_road_20261130/patchwork_latency/candidate.yaml'
    selection = promoted if backend == 'patchworkpp_local' else workspace / 'config/undulating_perception.yaml'
    config_file = output / 'perception.yaml'
    config_file.write_bytes(selection.read_bytes())
    footprint = nav['local_costmap']['local_costmap']['ros__parameters']['footprint']
    metadata = dict(run_id=run_id, backend=backend, hazards_enabled=hazards, enable_slope_filter=slopes,
                    physics_only=physics_only, performance_profile=profile, lidar=lidar, views=views,
                    domain=domain, master=master, spawn=truth['spawn'], goal=truth['goal'], footprint=json.loads(footprint),
                    min_stone_mark_height_m=.04, guard_aligned_sim_odom=True, deduplicate_aligned_sim_walls=True,
                    wall_ray_evidence=wall_evidence,
                    perception_file=str(selection.relative_to(workspace)),
                    perception_sha256=hashlib.sha256(config_file.read_bytes()).hexdigest())
    (output / 'trial.json').write_text(json.dumps(metadata, indent=2))
    print(f'UNDULATING_NAV_RUN {output}', flush=True)

    plugins = str(Path(get_package_prefix('lidar3d_sim')) / 'lib')
    sim = {'use_sim_time': True}
    gazebo = ExecuteProcess(cmd=['gzserver', '--verbose', str(world_file), '-s', 'libgazebo_ros_init.so',
                                 '--seed=862007'], output='screen', cwd=str(workspace),
                            additional_env={'DISPLAY': '', 'XAUTHORITY': '',
                                            'GAZEBO_PLUGIN_PATH': plugins + os.pathsep +
                                            os.environ.get('GAZEBO_PLUGIN_PATH', '')})
    required = RegisterEventHandler(OnProcessExit(
        target_action=gazebo, on_exit=[EmitEvent(event=Shutdown(reason='Undulating Gazebo server exited'))]))
    nodes = [required, gazebo, Node(package='robot_state_publisher', executable='robot_state_publisher',
                                    output='screen', parameters=[sim, {'robot_description': ParameterValue(robot, value_type=str)}])]
    if physics_only:
        return nodes
    nodes.extend([
        Node(package='lidar3d_nav_adapter', executable='slope_aware_scan_filter_node.py', output='screen',
             parameters=[sim, {'enable_slope_filter': slopes, 'footprint_json': footprint,
                               'guard_aligned_sim_odom': True}]),
        Node(package='lidar3d_perception', executable='perception_node.py', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
             parameters=[sim, {'world_frame': 'odom', 'target_frame': 'base_footprint_3d', 'fusion_mode': 'three',
                               'nearfield_enabled': False, 'early_backend': 'local_surface', 'surface_backend': backend,
                               'wall_ray_evidence': wall_evidence,
                               'publish_local_planes': False, 'config_file': str(config_file)}]),
        Node(package='lidar3d_nav_adapter', executable='nav2_risk_cloud_node.py', namespace='undulating_nav',
             output='screen', parameters=[sim, {'target_frame': 'base_footprint_3d', 'terrain_fixed_frame': 'odom',
                                               'use_detection_z': True, 'terrain_padding_m': .07,
                                               'max_horizontal_extent_m': .70, 'max_stone_height_m': .14,
                                               'min_stone_mark_height_m': metadata['min_stone_mark_height_m'],
                                               'immediate_stone_height_m': .04, 'confirm_fused_negative': True,
                                               'static_structure_map_topic': '/map',
                                               'deduplicate_aligned_sim_walls': metadata['deduplicate_aligned_sim_walls'],
                                               'input_topics': ['/lidar3d/detections_early', '/lidar3d/detections_three']}]),
        Node(package='lidar3d_nav_adapter', executable='goal_guard_node.py', output='screen',
             parameters=[sim, {'footprint_json': footprint}]),
    ])
    prefix = Path(get_package_prefix('lidar3d_bringup'))
    version = ET.parse(Path(get_package_share_directory('tf2_ros')) / 'package.xml').getroot().findtext('version')
    compat = {'LD_PRELOAD': str(prefix / 'lib/liblidar3d_demo3_tf2_compat.so')} if version == '0.25.23' else {}

    def nav_node(package, executable, remaps=()):
        return Node(package=package, executable=executable, name=executable, output='screen',
                    parameters=[str(params_file)], cwd=str(workspace), remappings=list(remaps), additional_env=compat)

    def lifecycle(name, children):
        return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name,
                    parameters=[sim, dict(autostart=True, node_names=children)], output='screen')

    nodes.extend([nav_node('nav2_map_server', 'map_server'), nav_node('nav2_amcl', 'amcl'),
                  lifecycle('lifecycle_manager_localization', ['map_server', 'amcl'])])
    specs = [('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
             ('nav2_smoother', 'smoother_server', []), ('nav2_planner', 'planner_server', []),
             ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
             ('nav2_bt_navigator', 'bt_navigator', []), ('nav2_waypoint_follower', 'waypoint_follower', []),
             ('nav2_velocity_smoother', 'velocity_smoother',
              [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', '/undulating_nav/cmd_vel')])]
    nodes.extend(nav_node(package, executable, remaps) for package, executable, remaps in specs)
    nodes.append(lifecycle('lifecycle_manager_navigation', [executable for _, executable, _ in specs]))
    render = desktop_render_env(arg('renderer')) if views else {}
    if 'gazebo' in views:
        nodes.append(ExecuteProcess(cmd=['gzclient'], output='screen', additional_env=render))
    if 'rviz' in views:
        display = undulating_rviz_config(yaml.safe_load((assets / 'demo3_navigation.rviz').read_text()))
        rviz = output / 'navigation.rviz'
        rviz.write_text(yaml.safe_dump(display, sort_keys=False))
        nodes.append(Node(package='rviz2', executable='rviz2', parameters=[sim], output='screen',
                          arguments=['-d', str(rviz)], additional_env=render))
    return nodes


def generate_launch_description():
    defaults = dict(surface_backend='patchworkpp_local', enable_slope_filter='true', hazards_enabled='true',
                    performance_profile='desktop', view='rviz', renderer='auto', physics_only='false',
                    wall_ray_evidence='true')
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()] +
                             [OpaqueFunction(function=setup)])
