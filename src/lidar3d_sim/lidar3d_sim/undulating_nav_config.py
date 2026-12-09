"""Independent robot, Nav2 and sensor configuration for the composite road."""

from copy import deepcopy
import xml.etree.ElementTree as ET

from .demo3_room import navigation_parameters
from .scene import make_world
from .undulating_road import DEFAULT_SPAWN


def undulating_robot_urdf(urdf_xml, lidar_config):
    robot = ET.fromstring(urdf_xml)
    robot.find("./link[@name='base_footprint']").set('name', 'base_footprint_3d')
    robot.find("./joint[@name='base_joint']/parent").set('link', 'base_footprint_3d')
    drive = robot.find(".//plugin[@name='diff_drive']")
    drive.find('publish_odom').text = 'false'
    drive.find('publish_odom_tf').text = 'false'
    drive.find('robot_base_frame').text = 'base_footprint_3d'
    next(item for item in drive.findall('ros/remapping') if item.text.startswith('cmd_vel:=')
         ).text = 'cmd_vel:=/undulating_nav/cmd_vel'
    robot.find(".//plugin[@name='laser_controller']/ros/remapping").text = '~/out:=/undulating_nav/scan_raw'
    ET.SubElement(ET.SubElement(robot, 'gazebo'), 'plugin', name='odometry_3d', filename='liblidar3d_odometry_3d.so')
    scene, _ = make_world(lidar_config, 'void')
    sensor = ET.fromstring(scene).find('.//sensor')
    sensor.set('name', 'undulating_lidar3d')
    sensor.find('pose').text = '.12 0 .60 0 0 0'
    plugin = sensor.find('plugin')
    plugin.find('frame_name').text = 'undulating_lidar3d'
    ros = plugin.find('ros')
    ros.remove(ros.find('remapping'))
    ET.SubElement(robot, 'gazebo', reference='base_footprint_3d').append(sensor)
    ET.SubElement(robot, 'link', name='undulating_lidar3d')
    joint = ET.SubElement(robot, 'joint', name='undulating_lidar3d_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='base_footprint_3d')
    ET.SubElement(joint, 'child', link='undulating_lidar3d')
    ET.SubElement(joint, 'origin', xyz='.12 0 .60', rpy='0 0 0')
    return ET.tostring(robot, encoding='unicode')


def undulating_nav2_parameters(original, map_yaml_rel, use_terrain=True, cruise_speed=.55):
    params = navigation_parameters(original, use_terrain=use_terrain, align_goal_heading=True, cruise_speed=cruise_speed)
    params['map_server']['ros__parameters']['yaml_filename'] = str(map_yaml_rel)
    spawn_x, spawn_y, _, spawn_yaw = DEFAULT_SPAWN
    params['amcl']['ros__parameters'].update(set_initial_pose=True,
                                           initial_pose=dict(x=spawn_x, y=spawn_y, z=0., yaw=spawn_yaw))
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        obstacle = costmap['obstacle_layer']
        heights = {'min_obstacle_height': -2.0, 'max_obstacle_height': 3.0}
        obstacle.update(heights)
        obstacle['scan'].update(heights)
        if use_terrain:
            costmap['terrain_layer']['terrain']['topic'] = '/undulating_nav/risk_cloud'
    params['global_costmap']['global_costmap']['ros__parameters']['publish_frequency'] = 2.0
    return params


def undulating_rviz_config(template):
    display = deepcopy(template)
    displays = display['Visualization Manager']['Displays']
    for item in displays:
        name = item.get('Name')
        if name in ('Map', 'Global Costmap', 'Local Costmap') and isinstance(item.get('Topic'), dict):
            item['Topic']['Durability Policy'] = 'Transient Local'
        elif name == 'RobotModel' and isinstance(item.get('Description Topic'), dict):
            item['Description Topic']['Durability Policy'] = 'Transient Local'
        elif name == 'Goal Pose' and isinstance(item.get('Topic'), dict):
            item['Topic']['Value'] = '/undulating_nav/accepted_goal_pose'
    displays.append({
        'Class': 'rviz_default_plugins/PointCloud2', 'Name': '3D Terrain Risk',
        'Enabled': True, 'Value': True, 'Style': 'Flat Squares', 'Size (m)': .035,
        'Color Transformer': 'FlatColor', 'Color': '255; 90; 60', 'Decay Time': .2,
        'Topic': {'Value': '/undulating_nav/risk_cloud', 'Depth': 5, 'Reliability Policy': 'Reliable'}})
    displays.append({
        'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Goal Guard Alert',
        'Enabled': True, 'Value': True,
        'Topic': {'Value': '/undulating_nav/goal_guard_markers', 'Depth': 5,
                  'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
                  'Reliability Policy': 'Reliable'}})
    for tool in display['Visualization Manager'].get('Tools', []):
        if tool.get('Class') == 'rviz_default_plugins/SetGoal' and isinstance(tool.get('Topic'), dict):
            tool['Topic']['Value'] = '/undulating_nav/goal_pose_request'
    current_view = display['Visualization Manager']['Views']['Current']
    current_view['Focal Point'] = {'X': 16.0, 'Y': 0.0, 'Z': 0.0}
    current_view['Distance'] = 30.0
    current_view['Pitch'] = 1.25
    current_view['Yaw'] = -1.5707963
    geometry = display.setdefault('Window Geometry', {})
    geometry['Width'] = min(int(geometry.get('Width', 1600)), 1600)
    geometry['Height'] = min(int(geometry.get('Height', 900)), 900)
    geometry['X'] = 60
    geometry['Y'] = 40
    return display
