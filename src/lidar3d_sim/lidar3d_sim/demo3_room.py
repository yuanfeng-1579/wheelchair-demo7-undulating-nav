"""Generate an isolated version of the existing Demo3 room."""
from copy import deepcopy
from dataclasses import asdict, dataclass
from math import pi
import subprocess
import xml.etree.ElementTree as ET

from .scene import make_world


@dataclass(frozen=True)
class Hazard:
    x: float
    y: float
    width: float
    length: float
    depth: float


TERRAIN = {'stone': Hazard(13.35, 3., .12, .12, .05),
           'pit': Hazard(14.60, 3., .34, .34, .05)}
DEFAULT_SCENE = 'varied'
DEFAULT_PERFORMANCE = 'legacy'
PERFORMANCE_STEPS_MS = {'legacy': 1, 'balanced': 4, 'fast': 4, 'desktop': 4}
PERFORMANCE_RANGE_M = {'fast': 8., 'desktop': 5.5}
REGIONAL_SCENES = ('distributed', DEFAULT_SCENE)
SCENES = ('flat', 'stone', 'pit', 'mixed', *REGIONAL_SCENES)
SPAWN = (12., 3., .15, 0.)
ROOM_GOAL = (15.40, 3.)


@dataclass(frozen=True)
class RoomRoute:
    start: tuple[float, float, float, float]
    goal: tuple[float, float]
    stone: Hazard
    pit: Hazard


def straight_route(start_x, goal_x, y, stone_x, pit_x):
    return RoomRoute((start_x,y,.15,0. if goal_x>start_x else pi), (goal_x,y),
                     Hazard(stone_x,y,.12,.12,.05), Hazard(pit_x,y,.34,.34,.05))


REGIONAL_ROUTES = {
    'south': straight_route(12.,15.1,3.,13.0,14.1),
    'southwest': straight_route(5.05,1.4,3.6,3.7,2.5),
    'southeast': straight_route(19.,22.65,3.6,20.3,21.45),
    'hall': straight_route(10.65,14.5,7.9,11.85,13.20),
    'northwest': straight_route(4.95,1.4,15.,3.7,2.5),
    'northeast': straight_route(19.,22.65,14.4,20.3,21.45),
}

# Shape, longitudinal length, lateral width, and height/depth in metres.
VARIED_GEOMETRY = {
    'south': (('box', .12, .12, .05), ('rectangle', .34, .34, .05)),
    'southwest': (('irregular', .15, .12, .065), ('bowl', .42, .36, .065)),
    'southeast': (('box', .10, .14, .05), ('rectangle', .36, .30, .06)),
    'hall': (('irregular', .16, .14, .075), ('bowl', .40, .38, .07)),
    'northwest': (('box', .18, .10, .08), ('rectangle', .38, .32, .08)),
    'northeast': (('irregular', .14, .16, .06), ('bowl', .42, .36, .075)),
}


def scene_spawn(scene, region):
    if not region:
        return SPAWN
    if scene not in REGIONAL_SCENES or region not in REGIONAL_ROUTES:
        raise ValueError('regional start requires a region from a multi-room scene')
    return REGIONAL_ROUTES[region].start


def scene_truth(scene):
    if scene not in SCENES:
        raise ValueError(f'unknown room scene: {scene}')
    if scene in REGIONAL_SCENES:
        targets = {f'{region}_{kind}':dict(asdict(getattr(route,kind)),kind=kind,region=region)
                   for region,route in REGIONAL_ROUTES.items() for kind in ('stone','pit')}
        if scene==DEFAULT_SCENE:
            for region, pair in VARIED_GEOMETRY.items():
                for kind, (shape, length, width, depth) in zip(('stone','pit'),pair):
                    targets[f'{region}_{kind}'].update(shape=shape,length=length,width=width,depth=depth)
        return targets
    return {key:asdict(value) for key,value in TERRAIN.items() if scene in (key,'mixed')}


def add_box(world, name, bounds, template, color=None):
    model=ET.SubElement(world,'model',name=name)
    ET.SubElement(model,'static').text='true'
    x0,x1,y0,y1,z0,z1=bounds
    center=((x0+x1)/2,(y0+y1)/2,(z0+z1)/2,0,0,0)
    ET.SubElement(model,'pose').text=' '.join(map(str,center))
    link=ET.SubElement(model,'link',name='link')
    for tag in ('collision','visual'):
        item=deepcopy(template.find(tag))
        geom=item.find('geometry')
        geom.remove(geom[0])
        ET.SubElement(ET.SubElement(geom,'box'),'size').text=f'{x1-x0} {y1-y0} {z1-z0}'
        if tag=='visual' and color:
            for term in ('ambient','diffuse'):
                item.find(f'material/{term}').text=color
        link.append(item)


def add_terrain_mesh(world, name, target, directory):
    from .terrain_trials import make_trial, write_entity

    x, y = target['x'], target['y']
    length, width, depth = target['length'], target['width'], target['depth']
    plane = [0.,0.,0.]
    if target['shape']=='bowl':
        from .pit_trials import pit_meshes

        parts, _ = pit_meshes(plane,x-length/2,y,length,width,depth,'bowl')
        mesh = parts[-1]
    else:
        seed = list(REGIONAL_ROUTES).index(target['region'])
        trial = make_trial(seed,kind='stone',shape='irregular',road_plane=plane,
                           dimensions=dict(length=length,width=width,height=depth))
        mesh = trial['meshes'][-1]
        cx, cy, _ = trial['truth'][0]['center']
        mesh['vertices'] = [[vx+x-cx,vy+y-cy,vz] for vx,vy,vz in mesh['vertices']]
    entity = ET.fromstring(write_entity({'meshes':[mesh]},directory,'lidar3d_'+name))
    world.append(entity.find('model'))


def build_room(path, scene, mesh_directory=None):
    targets=scene_truth(scene)
    if scene==DEFAULT_SCENE and mesh_directory is None:
        raise ValueError('The varied scene requires a directory for generated meshes')
    root=ET.parse(path).getroot()
    world=root.find('world')
    floor=world.find('model[@name="ground_plane"]')
    template=floor.find('link')
    pits={name:target for name,target in targets.items() if target.get('kind',name)=='pit'}
    if pits:
        world.remove(floor)
        cuts={}
        for name,pit in pits.items():
            xl,xh=pit['x']-pit['length']/2,pit['x']+pit['length']/2
            yl,yh=pit['y']-pit['width']/2,pit['y']+pit['width']/2
            cuts[name]=(xl,xh,yl,yh)
            suffix='' if name=='pit' else '_'+name
            if pit.get('shape')=='bowl':
                add_terrain_mesh(world,name,pit,mesh_directory)
            else:
                add_box(world,'floor_pit_bottom'+suffix,(*cuts[name],-.28,-pit['depth']),
                        template,'.32 .36 .39 1')
        x_edges=sorted({0.,24.,*(x for bounds in cuts.values() for x in bounds[:2])})
        for i,(x0,x1) in enumerate(zip(x_edges,x_edges[1:])):
            center=(x0+x1)/2
            openings=sorted((lo,hi) for xl,xh,lo,hi in cuts.values() if xl<center<xh)
            lower=0.
            for j,(lo,hi) in enumerate(openings+[(18.,18.)]):
                if lo<lower:
                    raise ValueError('overlapping pit openings')
                if lower<lo:
                    add_box(world,f'floor_slab_{i}_{j}',(x0,x1,lower,lo,-.28,0.),template)
                lower=hi
    for name,stone in targets.items():
        if stone.get('kind',name)!='stone':
            continue
        if stone.get('shape')=='irregular':
            add_terrain_mesh(world,name,stone,mesh_directory)
            continue
        x,y=stone['x'],stone['y']
        sx,sy=stone['length']/2,stone['width']/2
        add_box(world,'lidar3d_'+name,(x-sx,x+sx,y-sy,y+sy,0,stone['depth']),
                template,'.42 .30 .19 1')
    ET.indent(root)
    return ET.tostring(root,encoding='unicode')


def desktop_views(headless, view):
    views = {'both': ('gazebo', 'rviz'), 'gazebo': ('gazebo',), 'rviz': ('rviz',), 'none': ()}
    if view not in views:
        raise ValueError(f'view must be one of {", ".join(views)}')
    return () if headless else views[view]


def desktop_render_env(renderer):
    if renderer not in ('auto', 'nvidia', 'system', 'software'):
        raise ValueError('renderer must be auto, nvidia, system or software')
    if renderer == 'auto':
        try:
            probe = subprocess.run(['xrandr', '--listproviders'], capture_output=True, text=True, timeout=3)
            renderer = 'nvidia' if probe.returncode == 0 and 'name:NVIDIA-G' in probe.stdout else 'system'
        except (OSError, subprocess.TimeoutExpired):
            renderer = 'system'
    variables = {'LIBGL_ALWAYS_SOFTWARE': '1' if renderer == 'software' else '0'}
    if renderer == 'software':
        variables['LP_NUM_THREADS'] = '2'
    if renderer == 'nvidia':
        variables.update(__NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia')
    return variables


def demo6_rviz_config(template, terrain=True):
    display = deepcopy(template)
    displays = display['Visualization Manager']['Displays']
    for item in displays:
        name = item.get('Name')
        if name in ('Map', 'Global Costmap', 'Local Costmap') and isinstance(item.get('Topic'), dict):
            item['Topic']['Durability Policy'] = 'Transient Local'
        elif name == 'RobotModel' and isinstance(item.get('Description Topic'), dict):
            item['Description Topic']['Durability Policy'] = 'Transient Local'
    if terrain:
        displays.append({
            'Class': 'rviz_default_plugins/PointCloud2', 'Name': '3D Terrain Risk',
            'Enabled': True, 'Value': True, 'Style': 'Flat Squares', 'Size (m)': .035,
            'Color Transformer': 'FlatColor', 'Color': '255; 90; 60', 'Decay Time': 0.2,
            'Topic': {'Value': '/demo3_fusion/risk_cloud', 'Depth': 5,
                      'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile',
                      'History Policy': 'Keep Last'}})
    geometry = display.setdefault('Window Geometry', {})
    geometry['Width'] = min(int(geometry.get('Width', 1600)), 1600)
    geometry['Height'] = min(int(geometry.get('Height', 900)), 900)
    geometry['X'] = 60
    geometry['Y'] = 40
    return display


def configure_performance(room, lidar_config, profile):
    if profile not in PERFORMANCE_STEPS_MS:
        raise ValueError(f'unknown Demo3 performance profile: {profile}')
    step_ms = PERFORMANCE_STEPS_MS[profile]
    step, update_rate = step_ms/1000, 1000/step_ms
    physics = room.find('world/physics')
    physics.find('max_step_size').text = str(step)
    physics.find('real_time_update_rate').text = str(update_rate)
    sensor = dict(lidar_config, physics_max_step_size_s=step, physics_update_rate_hz=update_rate)
    if profile in PERFORMANCE_RANGE_M:
        sensor['range_max_m'] = PERFORMANCE_RANGE_M[profile]
    return sensor


def robot_with_lidar(urdf, lidar_config):
    root=ET.fromstring(urdf)
    laser=root.find('.//plugin[@name="laser_controller"]/ros/remapping')
    laser.text='~/out:=/demo3_fusion/scan_raw'
    drive=root.find('.//plugin[@name="diff_drive"]/ros/remapping')
    drive.text='cmd_vel:=/demo3_fusion/cmd_vel'
    scene,_=make_world(lidar_config,'void')
    sensor=ET.fromstring(scene).find('.//sensor')
    sensor.set('name','room_lidar3d')
    sensor.find('pose').text='.12 0 .50 0 0 0'
    plugin=sensor.find('plugin')
    plugin.find('frame_name').text='demo3_lidar3d'
    ros=plugin.find('ros')
    ros.remove(ros.find('remapping'))
    ET.SubElement(root,'gazebo',reference='base_link').append(sensor)
    ET.SubElement(root,'link',name='demo3_lidar3d')
    joint=ET.SubElement(root,'joint',name='demo3_lidar3d_joint',type='fixed')
    ET.SubElement(joint,'parent',link='base_link')
    ET.SubElement(joint,'child',link='demo3_lidar3d')
    ET.SubElement(joint,'origin',xyz='.12 0 .50',rpy='0 0 0')
    return ET.tostring(root,encoding='unicode')


def navigation_parameters(original, use_terrain=True, align_goal_heading=False, cruise_speed=None):
    params=deepcopy(original)
    # Extend the global obstacle cost through the 0.40 m radius to the
    # corners of the rectangular navigation footprint.
    global_costmap = params['global_costmap']['global_costmap']['ros__parameters']
    global_costmap['inflation_layer']['inflation_radius'] = .40
    controller=params['controller_server']['ros__parameters']['FollowPath']
    if cruise_speed is not None:
        controller['desired_linear_vel']=cruise_speed
        smoother=params['velocity_smoother']['ros__parameters']['max_velocity']
        smoother[0]=max(smoother[0],cruise_speed)
    if align_goal_heading:
        controller['primary_controller']=controller['plugin']
        controller['plugin']='nav2_rotation_shim_controller::RotationShimController'
        # Leave en-route heading to RPP, especially while crossing a doorway.
        controller['angular_dist_threshold']=pi
        controller['rotate_to_goal_heading']=True
    if not use_terrain:
        return params
    for name in ('global_costmap','local_costmap'):
        cost=params[name][name]['ros__parameters']
        layers=cost['plugins']
        layers.insert(layers.index('inflation_layer'),'terrain_layer')
        cost['terrain_layer']={
            'plugin':'nav2_costmap_2d::ObstacleLayer','enabled':True,
            'footprint_clearing_enabled':False,'observation_sources':'terrain',
            'terrain':{'topic':'/demo3_fusion/risk_cloud','data_type':'PointCloud2',
                       'sensor_frame':'base_footprint',
                       'marking':True,'clearing':False,'min_obstacle_height':.02,
                       'max_obstacle_height':.40,'obstacle_max_range':5.5}}
    return params
