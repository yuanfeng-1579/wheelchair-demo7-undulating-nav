#!/usr/bin/env python3
"""兼容库使用系统头文件 ABI，防止 ROS 升级后误加载旧二进制。"""
import xml.etree.ElementTree as ET

path = '/opt/ros/humble/share/tf2_ros/package.xml'
version = ET.parse(path).getroot().findtext('version')
if version != '0.25.23':
    raise SystemExit(f'TF2 版本为 {version}；本地兼容源针对 0.25.23，需先匹配版本后再启动视频二。')
print('TF2_COMPAT_VERSION 0.25.23')
