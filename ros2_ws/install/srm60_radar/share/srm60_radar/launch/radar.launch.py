#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一键启动 SRM60RW20 雷达节点，加载 config/radar.yaml 参数。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("srm60_radar")
    cfg = os.path.join(pkg, "config", "radar.yaml")

    return LaunchDescription([
        Node(
            package="srm60_radar",
            executable="radar_node",
            name="radar_node",
            output="screen",
            emulate_tty=True,
            parameters=[cfg],
        ),
    ])
