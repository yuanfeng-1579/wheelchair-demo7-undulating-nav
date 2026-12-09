"""Generate actual Gazebo collision geometry; truth is a separate offline output."""
import copy
import math
import xml.etree.ElementTree as ET

def validate_config(config):
    c=copy.deepcopy(config)
    for name in ('horizontal_samples','vertical_samples'):
        if isinstance(c[name],bool) or int(c[name])!=c[name] or not 2<=int(c[name])<=65535:
            raise ValueError('invalid sample count: '+name)
        c[name]=int(c[name])
    for key in ('horizontal_min_deg','horizontal_max_deg','vertical_min_deg','vertical_max_deg',
                'range_min_m','range_max_m','range_noise_stddev_m','mount_height_m','mount_pitch_deg','update_rate_hz'):
        c[key]=float(c[key])
        if not math.isfinite(c[key]):raise ValueError('non-finite '+key)
    if c['sensor_type'] not in ('ray', 'gpu_ray') or c['horizontal_resolution']!=1 or c['vertical_resolution']!=1:
        raise ValueError('ray and gpu_ray require horizontal and vertical resolution 1')
    if c['horizontal_min_deg']>=c['horizontal_max_deg'] or c['vertical_min_deg']>=c['vertical_max_deg']:
        raise ValueError('angle limits must increase')
    if not 0<c['range_min_m']<c['range_max_m'] or c['range_noise_stddev_m']<0 or c['mount_height_m']<=0 or c['update_rate_hz']<=0:
        raise ValueError('invalid range/noise/height/rate')
    profile = c.get('scan_profile', 'uniform')
    if profile not in ('uniform', 'focus_2_3m'):
        raise ValueError('unknown scan profile')
    if profile == 'focus_2_3m' and (c['sensor_type'], c['vertical_samples'],
                                  c['vertical_min_deg'], c['vertical_max_deg'],
                                  c['mount_height_m']) != ('ray', 128, -50., -5., .6):
        raise ValueError('focused profile requires standard mount, angular limits and 128 CPU lines')
    if c['mount_pitch_deg']!=0:raise ValueError('phase2 validation currently assumes zero mount pitch')
    return c

def with_physics_pacing(config, profile):
    """Select a pacing profile for a generated static calibration world."""
    if profile == 'standard':
        return dict(config)
    if profile != 'fast_static' or config['sensor_type'] != 'ray':
        raise ValueError('fast_static pacing is for static CPU ray calibration only')
    return dict(config, physics_update_rate_hz=480)


def select_cleared_start(requested, scene, world, factory, moving):
    if requested not in ('auto', 'true', 'false'):
        raise ValueError('cleared_start must be auto, true or false')
    eligible = not (world or factory or moving) and scene in ('flat', 'stone', 'pothole')
    if requested == 'true' and not eligible:
        raise ValueError('cleared_start requires a generated paved road without external spawning')
    return eligible and requested != 'false'


def validate_cleared_start_distance(scene, distance):
    if scene not in ('flat','stone','pothole') or (
            scene in ('stone','pothole') and not math.isfinite(distance) or
            scene in ('stone','pothole') and distance < .60):
        raise ValueError('cleared start requires paved road and target near edge >= 0.60 m')


def make_world(config,scene='stone',target=None,*,clear_start=False):
    c=validate_config(config)
    if scene not in ('flat','stone','pothole','void','dropoff','range_wall'):raise ValueError('unknown scene')
    t={'distance':1.,'length':.1,'width':.1,'height':.05,'depth':.05,'lateral':0.}
    t.update(target or {})
    if any(not math.isfinite(float(x)) for x in t.values()) or t['distance']<=0 or any(t[x]<=0 for x in ('length','width','height','depth')):
        raise ValueError('positive finite target geometry required')
    if clear_start:
        validate_cleared_start_distance(scene,t['distance'])
    if abs(t['lateral'])+t['width']/2>=20 or t['distance']+t['length']>=18:raise ValueError('target outside road')
    root=ET.Element('sdf',version='1.6');world=ET.SubElement(root,'world',name='lidar3d_ray_test')
    def child(parent,name,value,**attrib):
        el=ET.SubElement(parent,name,**attrib);el.text=str(value);return el
    child(world,'gravity','0 0 -9.81')
    physics=ET.SubElement(world,'physics',name='default',type='ode')
    child(physics,'max_step_size',c.get('physics_max_step_size_s',.005));child(physics,'real_time_update_rate',c.get('physics_update_rate_hz',200))
    sc=ET.SubElement(world,'scene');child(sc,'ambient','.5 .5 .5 1');child(sc,'background','.75 .82 .9 1');child(sc,'shadows','false')
    light=ET.SubElement(world,'light',name='sun',type='directional');child(light,'pose','0 0 10 0 0 0');child(light,'diffuse','.8 .8 .8 1');child(light,'direction','-.3 .1 -1')
    boxes=[]
    def box(name,role,low,high):
        if any(b<=a for a,b in zip(low,high)):raise ValueError('empty collision box')
        boxes.append({'name':name,'role':role,'min':list(low),'max':list(high)})
        model=ET.SubElement(world,'model',name=name);child(model,'static','true')
        child(model,'pose',' '.join(str((a+b)/2) for a,b in zip(low,high))+' 0 0 0')
        link=ET.SubElement(model,'link',name='body')
        for kind in ('collision','visual'):
            obj=ET.SubElement(link,kind,name='shape');geometry=ET.SubElement(obj,'geometry');shape=ET.SubElement(geometry,'box')
            child(shape,'size',' '.join(str(b-a) for a,b in zip(low,high)))
            if kind=='visual':
                material=ET.SubElement(obj,'material');color='0.8 0.25 0.05 1' if role=='stone' else ('0.1 0.25 0.55 1' if role=='pothole_bottom' else '.3 .3 .3 1')
                child(material,'ambient',color);child(material,'diffuse',color)
    d,l,w,y=t['distance'],t['length'],t['width'],t['lateral']
    if scene in ('flat','stone'):box('road','ground',[-2,-20,-.4],[18,20,0])
    if scene=='stone':box('stone','stone',[d,y-w/2,0],[d+l,y+w/2,t['height']])
    if scene=='pothole':
        box('near_road','ground',[-2,-20,-.4],[d,20,0])
        box('far_road','ground',[d+l,-20,-.4],[18,20,0])
        box('right_road','ground',[d,-20,-.4],[d+l,y-w/2,0])
        box('left_road','ground',[d,y+w/2,-.4],[d+l,20,0])
        box('pit_bottom','pothole_bottom',[d,y-w/2,-t['depth']-.2],[d+l,y+w/2,-t['depth']])
    if scene=='dropoff':box('near_road','ground',[-2,-20,-.4],[d,20,0])
    if scene=='range_wall':box('range_wall','range_wall',[d,-30,-30],[d+.02,30,10])
    model=ET.SubElement(world,'model',name='lidar3d_static_sensor');child(model,'static','true')
    link=ET.SubElement(model,'link',name='sensor_mount')
    visual=ET.SubElement(link,'visual',name='mount');child(visual,'pose',f'0 0 {c["mount_height_m"]/2} 0 0 0')
    geometry=ET.SubElement(visual,'geometry');cylinder=ET.SubElement(geometry,'cylinder');child(cylinder,'radius',.025);child(cylinder,'length',c['mount_height_m'])
    sensor=ET.SubElement(link,'sensor',name='standard_lidar',type=c['sensor_type']);child(sensor,'pose',f'0 0 {c["mount_height_m"]} 0 0 0')
    child(sensor,'always_on','true');child(sensor,'visualize','false');child(sensor,'update_rate',c['update_rate_hz'])
    ray=ET.SubElement(sensor,'ray');scan=ET.SubElement(ray,'scan')
    for axis in ('horizontal','vertical'):
        a=ET.SubElement(scan,axis);child(a,'samples',c[axis+'_samples']);child(a,'resolution',1)
        child(a,'min_angle',math.radians(c[axis+'_min_deg']));child(a,'max_angle',math.radians(c[axis+'_max_deg']))
    r=ET.SubElement(ray,'range');child(r,'min',c['range_min_m']);child(r,'max',c['range_max_m']);child(r,'resolution',.001)
    noise=ET.SubElement(ray,'noise');child(noise,'type','gaussian');child(noise,'mean',0);child(noise,'stddev',c['range_noise_stddev_m'])
    plugin=ET.SubElement(sensor,'plugin',name='lidar3d_ray_bridge',filename='liblidar3d_ray_bridge.so')
    ros=ET.SubElement(plugin,'ros');child(ros,'namespace','/lidar3d');child(ros,'remapping','/clock:=/lidar3d/clock')
    child(plugin,'frame_name','lidar3d/lidar')
    if c.get('scan_profile') == 'focus_2_3m':
        child(plugin, 'focused_lattice', 'true')
    ET.indent(root,space='  ')
    return '<?xml version="1.0"?>\n'+ET.tostring(root,encoding='unicode')+'\n',{
        'schema':1,'scene':scene,'target':t,'sensor_origin':[0.,0.,c['mount_height_m']],
        'sensor_rpy':[0.,0.,0.],'boxes':boxes,'sensor_config':c,
        **({'cleared_start':{'back_m':-.50,'front_m':.60,'half_width_m':.55}} if clear_start else {}),
        'truth_policy':'Offline evaluation only. Never published in scan/points or used for detection.'}
