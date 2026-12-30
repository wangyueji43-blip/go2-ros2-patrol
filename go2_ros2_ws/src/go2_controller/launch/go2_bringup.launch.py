"""启动本地 Go2 仿真、定位和导航。巡检由独立客户端显式发起。"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    ws = Path(os.environ.get("GO2_WS", os.getcwd())).resolve()
    project = ws.parent / "go2-learning"
    scene = project / "deploy_cpp/go2_indoor.mjb"
    actor = project / "onnx_lab/actor_static.onnx"
    nav = ws / LaunchConfiguration("params").perform(context)
    amcl = ws / "go2_amcl.yaml"
    grid = ws / "maps/go2_route_test.yaml"
    gui = LaunchConfiguration("gui").perform(context) == "true"
    for path in (scene, actor, nav, amcl, grid, grid.with_suffix(".pgm")):
        if not path.is_file():
            raise FileNotFoundError(f"缺少 {path}，请检查项目目录并执行 source env.sh")

    def bringup(filename, params, **extra):
        path = Path(get_package_share_directory("nav2_bringup")) / "launch" / filename
        args = dict(params_file=str(params), use_sim_time="false", **extra)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=args.items())

    actions = [
        Node(package="go2_controller", executable="go2_ros", output="log",
             arguments=[str(scene), str(actor)] + (["view"] if gui else []),
             on_exit=Shutdown(reason="Go2 simulation exited")),
        bringup("localization_launch.py", amcl, map=str(grid)),
        bringup("navigation_launch.py", nav),
    ]
    if gui:
        actions.append(Node(package="rviz2", executable="rviz2",
                            arguments=["-d", str(ws / "go2_nav2.rviz")]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("params", default_value="go2_nav2.yaml"),
        OpaqueFunction(function=start),
    ])
