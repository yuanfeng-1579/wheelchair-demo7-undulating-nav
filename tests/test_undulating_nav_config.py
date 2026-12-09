from copy import deepcopy
import fcntl
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import xacro
import yaml


WORKSPACE = Path(__file__).resolve().parents[1]
ASSETS = WORKSPACE / 'src/lidar3d_bringup/demo3_assets'


def test_costmap_uses_wide_scan_z_without_widening_terrain_marks():
    from lidar3d_sim.undulating_nav_config import undulating_nav2_parameters

    original = yaml.safe_load((ASSETS / 'nav2_params_demo3_amcl.yaml').read_text())
    backup = deepcopy(original)
    generated = undulating_nav2_parameters(original, 'results/undulating_nav/test/undulating_road.yaml')
    assert original == backup
    for name in ('local_costmap', 'global_costmap'):
        params = generated[name][name]['ros__parameters']
        obstacle = params['obstacle_layer']
        assert obstacle['min_obstacle_height'] == obstacle['scan']['min_obstacle_height'] == -2.0
        assert obstacle['max_obstacle_height'] == obstacle['scan']['max_obstacle_height'] == 3.0
        assert params['plugins'].index('terrain_layer') < params['plugins'].index('inflation_layer')
        terrain = params['terrain_layer']['terrain']
        assert terrain['topic'] == '/undulating_nav/risk_cloud'
        assert terrain['min_obstacle_height'] == .02
        assert terrain['max_obstacle_height'] == .40
        assert terrain['marking'] and not terrain['clearing']
    assert generated['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'] == .55


def test_urdf_copy_has_single_odometry_authority_and_isolated_sensor_frames():
    from lidar3d_sim.undulating_nav_config import undulating_robot_urdf

    original = xacro.process_file(str(ASSETS / 'diffbot.urdf.xacro')).toxml()
    lidar = yaml.safe_load((WORKSPACE / 'config/standard_lidar.yaml').read_text())
    new = ET.fromstring(undulating_robot_urdf(original, lidar))
    drive = new.find(".//plugin[@name='diff_drive']")
    assert drive.findtext('publish_odom') == drive.findtext('publish_odom_tf') == 'false'
    assert 'cmd_vel:=/undulating_nav/cmd_vel' in [item.text for item in drive.findall('ros/remapping')]
    assert new.find(".//plugin[@filename='liblidar3d_odometry_3d.so']") is not None
    assert new.find("./joint[@name='base_joint']/parent").get('link') == 'base_footprint_3d'
    assert new.find("./joint[@name='undulating_lidar3d_joint']/origin").get('xyz').split() == ['.12', '0', '.60']
    assert new.findtext(".//sensor[@name='undulating_lidar3d']/plugin/frame_name") == 'undulating_lidar3d'
    assert new.findtext(".//plugin[@name='laser_controller']/ros/remapping") == '~/out:=/undulating_nav/scan_raw'


def test_goal_heading_is_aligned_in_place_without_looser_goal_tolerance():
    from lidar3d_sim.undulating_nav_config import undulating_nav2_parameters

    original = yaml.safe_load((ASSETS / 'nav2_params_demo3_amcl.yaml').read_text())
    built = undulating_nav2_parameters(original, 'results/undulating_nav/test/undulating_road.yaml')
    old = original['controller_server']['ros__parameters']
    control = built['controller_server']['ros__parameters']
    assert control['goal_checker'] == old['goal_checker']
    assert control['FollowPath']['rotate_to_goal_heading']
    assert control['FollowPath']['primary_controller'] == old['FollowPath']['plugin']
    assert control['FollowPath']['angular_dist_threshold'] > 3.14


def _run_undulating_launcher(available_kib=11500000, lock=False):
    with tempfile.TemporaryDirectory() as path:
        workspace = Path(path)
        scripts = workspace / 'scripts'
        scripts.mkdir()
        (workspace / 'tmp').mkdir()
        launch = scripts / 'run_undulating_nav.sh'
        shutil.copy(WORKSPACE / 'scripts/run_undulating_nav.sh', launch)
        stub = scripts / 'env.sh'
        stub.write_text('#!/bin/bash\nexit 0\n')
        stub.chmod(0o755)
        fake_tools = workspace / 'bin'
        fake_tools.mkdir()
        (fake_tools / 'systemctl').write_text('#!/bin/bash\nexit 0\n')
        (fake_tools / 'systemctl').chmod(0o755)
        (fake_tools / 'systemd-run').write_text("#!/bin/bash\nprintf '%s\\n' \"$@\"\n")
        (fake_tools / 'systemd-run').chmod(0o755)
        (fake_tools / 'awk').write_text(f'#!/bin/bash\necho {available_kib}\n')
        (fake_tools / 'awk').chmod(0o755)
        env = dict(os.environ, PATH=f'{fake_tools}:{os.environ["PATH"]}')
        with (workspace / 'tmp/undulating_sim.lock').open('w') as handle:
            if lock:
                fcntl.flock(handle, fcntl.LOCK_EX)
            return subprocess.run([str(launch), 'view:=both'], env=env, text=True, capture_output=True, timeout=4)


def _extract_memory_mib(lines, key):
    for line in lines:
        match = re.fullmatch(rf'{key}=(\d+)([MG])', line.strip())
        if match:
            value = int(match.group(1))
            return value * 1024 if match.group(2) == 'G' else value
    raise AssertionError(f'{key} not found in {lines}')


def test_undulating_nav_launcher_memory_budget_avoids_throttling_gui_at_8_2_gib():
    # At 8.2 GiB available RAM, integer-GiB truncation previously set MemoryHigh=4608M,
    # below the ~4.79 GiB RSS of gzserver + Nav2 + RViz + gzclient.
    at_8_2_gib = _run_undulating_launcher(available_kib=8598323)
    assert at_8_2_gib.returncode == 0, at_8_2_gib.stderr
    lines = at_8_2_gib.stdout.splitlines()
    assert '--scope' in lines
    assert 'MemorySwapMax=0' in lines
    high_mib = _extract_memory_mib(lines, 'MemoryHigh')
    max_mib = _extract_memory_mib(lines, 'MemoryMax')
    assert high_mib >= 5376, f'MemoryHigh={high_mib}M is too close to ~4.8 GiB GUI RSS'
    assert max_mib <= (8598323 // 1024) - 2048
    assert max_mib - high_mib >= 256

    at_11_gib = _run_undulating_launcher(available_kib=11500000)
    assert at_11_gib.returncode == 0, at_11_gib.stderr
    assert _extract_memory_mib(at_11_gib.stdout.splitlines(), 'MemoryMax') == 7168

    too_low = _run_undulating_launcher(available_kib=7340032)
    assert too_low.returncode == 69
    assert '--scope' not in too_low.stdout.splitlines()

    locked = _run_undulating_launcher(available_kib=11500000, lock=True)
    assert locked.returncode == 75
    assert '--scope' not in locked.stdout.splitlines()


def test_undulating_rviz_config_latches_static_displays_and_frames_corridor():
    from lidar3d_sim.undulating_nav_config import undulating_rviz_config

    template = yaml.safe_load((ASSETS / 'demo3_navigation.rviz').read_text())
    backup = deepcopy(template)
    generated = undulating_rviz_config(template)
    assert template == backup
    displays = {item.get('Name'): item for item in generated['Visualization Manager']['Displays']}
    assert displays['Map']['Topic']['Durability Policy'] == 'Transient Local'
    assert displays['Global Costmap']['Topic']['Durability Policy'] == 'Transient Local'
    assert displays['Local Costmap']['Topic']['Durability Policy'] == 'Transient Local'
    assert displays['RobotModel']['Description Topic']['Durability Policy'] == 'Transient Local'
    assert displays['3D Terrain Risk']['Topic']['Value'] == '/undulating_nav/risk_cloud'
    assert displays['Goal Pose']['Topic']['Value'] == '/undulating_nav/accepted_goal_pose'
    assert displays['Goal Guard Alert']['Class'] == 'rviz_default_plugins/MarkerArray'
    assert displays['Goal Guard Alert']['Topic']['Value'] == '/undulating_nav/goal_guard_markers'
    tools = {item.get('Class'): item for item in generated['Visualization Manager']['Tools']}
    assert tools['rviz_default_plugins/SetGoal']['Topic']['Value'] == '/undulating_nav/goal_pose_request'
    current_view = generated['Visualization Manager']['Views']['Current']
    assert 10.0 <= current_view['Focal Point']['X'] <= 22.0
    assert abs(current_view['Focal Point']['Y']) <= 0.5
    assert generated['Window Geometry']['Width'] <= 1920
    assert generated['Window Geometry']['Height'] <= 1080


def test_global_costmap_publishes_faster_than_replan_for_active_goal_guard():
    from lidar3d_sim.undulating_nav_config import undulating_nav2_parameters

    original = yaml.safe_load((ASSETS / 'nav2_params_demo3_amcl.yaml').read_text())
    built = undulating_nav2_parameters(original, 'results/undulating_nav/test/undulating_road.yaml')
    assert built['global_costmap']['global_costmap']['ros__parameters']['publish_frequency'] >= 2.0
