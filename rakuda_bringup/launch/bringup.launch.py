#!/usr/bin/env python3


# Bringup launch file for main components
# - rakuda_description: robot model and visualisation
# - rakuda_control: robot controllers and state publishers
# - head_motion_filter: head motion smoothing (needs head_controller loaded)
# - rakuda_vision: head camera (independent from the filter -> starts in parallel)
#
# Sequenza osservata dal log:
#   control avviato -> head_controller spawnato dopo ~4.5 s
#   filtro avviato a +1 s -> 4-5 retry di switch_controller prima del successo
# Quindi: filtro ritardato a 5.5 s, camera in parallelo a 1.5 s (indipendente).


from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, LogInfo, EmitEvent, TimerAction
from launch.event_handlers import OnProcessStart, OnProcessExit
from launch.events import Shutdown


def generate_launch_description():
    # 1) ros2 launch rakuda_description description.launch.py
    desc_proc = ExecuteProcess(
        cmd=["ros2", "launch", "rakuda_description", "description.launch.py"],
        output="screen",
        emulate_tty=True,
    )

    # 2) ros2 launch rakuda_control control.launch.py
    control_proc = ExecuteProcess(
        cmd=["ros2", "launch", "rakuda_control", "control.launch.py"],
        output="screen",
        emulate_tty=True,
    )

    # 3) ros2 run rakuda_tools head_motion_filter
    head_motion_filter_proc = ExecuteProcess(
        cmd=["ros2", "run", "rakuda_tools", "head_motion_filter",
             "--ros-args", "-p", "wait_for_switch_service_sec:=20.0"],
        output="screen",
        emulate_tty=True,
    )

    # 4) ros2 launch rakuda_vision head_camera_335.launch.py
    camera_proc = ExecuteProcess(
        cmd=["ros2", "launch", "rakuda_vision", "head_camera_335.launch.py"],
        output="screen",
        emulate_tty=True,
    )

    # Delay tarati sul log reale del bringup:
    # - head_controller viene spawnato ~4.5 s dopo l'avvio di control:
    #   5.5 s evita i retry di switch_controller del filtro.
    # - la camera non dipende dal filtro: parte in parallelo poco dopo control
    #   (init camera ~1.3 s + discovery, nessun vincolo su TF/controller).
    delay_desc_to_control = 1.5
    delay_control_to_filter = 1.0
    delay_control_to_camera = 1.5

    start_control_when_desc_starts = RegisterEventHandler(
        OnProcessStart(
            target_action=desc_proc,
            on_start=[
                LogInfo(msg="[bringup] description avviato -> avvio control..."),
                TimerAction(period=delay_desc_to_control, actions=[control_proc]),
            ],
        )
    )

    start_filter_and_camera_when_control_starts = RegisterEventHandler(
        OnProcessStart(
            target_action=control_proc,
            on_start=[
                LogInfo(msg="[bringup] control avviato -> camera a +1.5s, head_motion_filter a +5.5s..."),
                TimerAction(period=delay_control_to_camera, actions=[camera_proc]),
                TimerAction(period=delay_control_to_filter, actions=[head_motion_filter_proc]),
            ],
        )
    )

    # Se muore uno dei processi, chiude tutto (bringup "fail-fast")
    shutdown_on_desc_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=desc_proc,
            on_exit=[
                LogInfo(msg="[bringup] description terminato -> shutdown"),
                EmitEvent(event=Shutdown(reason="description exited")),
            ],
        )
    )
    shutdown_on_control_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=control_proc,
            on_exit=[
                LogInfo(msg="[bringup] control terminato -> shutdown"),
                EmitEvent(event=Shutdown(reason="control exited")),
            ],
        )
    )
    shutdown_on_filter_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=head_motion_filter_proc,
            on_exit=[
                LogInfo(msg="[bringup] head_motion_filter terminato -> shutdown"),
                EmitEvent(event=Shutdown(reason="head_motion_filter exited")),
            ],
        )
    )
    shutdown_on_camera_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=camera_proc,
            on_exit=[
                LogInfo(msg="[bringup] head_camera_335 terminato -> shutdown"),
                EmitEvent(event=Shutdown(reason="camera launch exited")),
            ],
        )
    )

    return LaunchDescription([
        LogInfo(msg="[bringup] avvio: description -> control -> {camera || head_motion_filter}"),
        desc_proc,

        start_control_when_desc_starts,
        start_filter_and_camera_when_control_starts,

        shutdown_on_desc_exit,
        shutdown_on_control_exit,
        shutdown_on_filter_exit,
        shutdown_on_camera_exit,
    ])
