#!/usr/bin/env python3
"""
demo_interazione.launch.py — Rakuda

Avvia lo stack completo della demo di interazione:
  t=0s   bringup (controller, robot_state_publisher, camera)
  t=5s   head_action, mouth_publisher, face_detection
  t=10s  look_at_link_target (face tracking -> /head_target)

NOTA: realtime_playground.py NON è incluso qui perché richiede stdin
interattivo (ENTER per fermare il turno). Usare demo_interazione.sh
che lancia questo file e poi il playground in foreground.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rakuda_bringup"),
                "launch",
                "bringup.launch.py",
            )
        )
    )

    head_action = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rakuda_head_action"),
                "launch",
                "head_action_launch.py",
            )
        )
    )

    mouth_publisher = Node(
        package="rakuda_tools",
        executable="mouth_publisher",
        name="mouth_publisher",
        output="screen",
    )

    face_detection = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("face_detection"),
                "launch",
                "face.launch.py",
            )
        )
    )

    look_at_face = Node(
        package="rakuda_tools",
        executable="look_at_link_target",
        name="look_at_link_target",
        output="screen",
        parameters=[
            {"target_link": "face_target"},
            {"offset_x": 0.0},
            {"offset_y": 0.0},
            {"offset_z": 0.0},
        ],
    )

    return LaunchDescription(
        [
            # t=0: base del sistema
            bringup,
            # t=5s: percezione e attuatori accessori (aspettano controller/camera)
            TimerAction(period=5.0, actions=[head_action, mouth_publisher, face_detection]),
            # t=10s: tracking (aspetta il TF face_target e il motion filter)
            TimerAction(period=10.0, actions=[look_at_face]),
        ]
    )
