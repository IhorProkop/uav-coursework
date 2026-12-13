import os
import tempfile
from functools import partial

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "uav_mission"
MISSION_NODES = ("mission_manager", "planner", "path_follower", "safety_monitor")


def package_path(*parts):
    return os.path.join(get_package_share_directory(PACKAGE), *parts)


def simulation_defaults():
    with open(package_path("config", "simulation.yaml"), encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def launch_value(context, name):
    return LaunchConfiguration(name).perform(context)


def scenario_file(name):
    candidate = (
        name if name.endswith(".yaml") else package_path("config", "scenarios", name + ".yaml")
    )
    if not os.path.isfile(candidate):
        raise RuntimeError(f"scenario file not found: {candidate}")
    return candidate


def nested_parameters(flat):
    tree = {}
    for name, item in flat.items():
        branch = tree
        *parents, leaf = name.split(".")
        for part in parents:
            branch = branch.setdefault(part, {})
        branch[leaf] = item
    return tree


def node_override_file(node_name, flat):
    content = {node_name: {"ros__parameters": nested_parameters(flat)}}
    with tempfile.NamedTemporaryFile(
        "w", prefix=node_name + "_", suffix=".yaml", delete=False
    ) as stream:
        yaml.safe_dump(content, stream)
        return stream.name


def build_nodes(context):
    value = partial(launch_value, context)
    parameter_files = [
        package_path("config", "mission_base.yaml"),
        scenario_file(value("scenario")),
    ]
    experiments = os.path.abspath(os.path.expanduser(value("experiments_dir")))
    actions = []
    for executable in MISSION_NODES:
        actions.append(
            Node(
                package=PACKAGE,
                executable=executable,
                name=executable,
                output="screen",
                emulate_tty=True,
                parameters=parameter_files,
            )
        )
    logger = Node(
        package=PACKAGE,
        executable="mission_logger",
        name="mission_logger",
        output="screen",
        emulate_tty=True,
        parameters=parameter_files
        + [node_override_file("mission_logger", {"output.directory": experiments})],
    )
    actions.append(logger)
    injector_files = list(parameter_files)
    if value("obstacle_x") and value("obstacle_y"):
        injector_overrides = {
            "obstacles.enabled": True,
            "obstacles.x_world": [float(value("obstacle_x"))],
            "obstacles.y_world": [float(value("obstacle_y"))],
        }
        injector_files.append(node_override_file("obstacle_injector", injector_overrides))
    actions.append(
        Node(
            package=PACKAGE,
            executable="obstacle_injector",
            name="obstacle_injector",
            output="screen",
            emulate_tty=True,
            parameters=injector_files,
        )
    )
    actions.append(
        Node(
            package=PACKAGE,
            executable="sensor_gate",
            name="sensor_gate",
            output="screen",
            emulate_tty=True,
            parameters=parameter_files,
        )
    )
    if value("shutdown_on_finish").lower() == "true":
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=logger,
                    on_exit=[EmitEvent(event=Shutdown(reason="mission logger finished"))],
                )
            )
        )
    return actions


def build_simulation(context):
    value = partial(launch_value, context)
    if value("simulation").lower() != "true":
        return []
    defaults = simulation_defaults()
    bringup = get_package_share_directory("ardupilot_gz_bringup")
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "iris_maze.launch.py")),
        launch_arguments={
            "lidar_dim": str(defaults["lidar_dim"]),
            "x": value("start_x") or str(defaults["start_x"]),
            "y": value("start_y") or str(defaults["start_y"]),
            "rviz": "false",
            "use_gz_sim_gui": value("gui"),
        }.items(),
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(package_path("launch", "slam.launch.py"))
    )
    actions = [simulation, slam]
    if value("rviz").lower() == "true":
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", package_path("rviz", "mission.rviz")],
                parameters=[{"use_sim_time": True}],
                output="log",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("scenario", default_value="t2_route"),
            DeclareLaunchArgument("simulation", default_value="true"),
            DeclareLaunchArgument("gui", default_value="false"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("start_x", default_value=""),
            DeclareLaunchArgument("start_y", default_value=""),
            DeclareLaunchArgument("obstacle_x", default_value=""),
            DeclareLaunchArgument("obstacle_y", default_value=""),
            DeclareLaunchArgument(
                "experiments_dir",
                default_value=os.environ.get("UAV_EXPERIMENTS_DIR", "experiments"),
            ),
            DeclareLaunchArgument("shutdown_on_finish", default_value="true"),
            OpaqueFunction(function=build_simulation),
            OpaqueFunction(function=build_nodes),
        ]
    )
