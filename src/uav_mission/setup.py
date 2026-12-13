from glob import glob

from setuptools import find_packages, setup

package_name = "uav_mission"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.lua")),
        ("share/" + package_name + "/config/scenarios", glob("config/scenarios/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ihor Prokop",
    maintainer_email="svatoslavprokop@gmail.com",
    description="Autonomous UAV mission control with grid path planning in simulation",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_manager = uav_mission.nodes.mission_manager:main",
            "planner = uav_mission.nodes.planner:main",
            "path_follower = uav_mission.nodes.path_follower:main",
            "safety_monitor = uav_mission.nodes.safety_monitor:main",
            "mission_logger = uav_mission.nodes.mission_logger:main",
            "obstacle_injector = uav_mission.nodes.obstacle_injector:main",
            "sensor_gate = uav_mission.nodes.sensor_gate:main",
            "spawn_obstacle = uav_mission.nodes.obstacle_injector:spawn_from_command_line",
            "experiment_report = uav_mission.reporting.experiment_report:main",
        ]
    },
)
