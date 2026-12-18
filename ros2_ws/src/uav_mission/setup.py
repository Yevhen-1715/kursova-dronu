from glob import glob

from setuptools import find_packages, setup

PACKAGE = "uav_mission"
NODES = f"{PACKAGE}.nodes"

setup(
    name=PACKAGE,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.py")),
        (f"share/{PACKAGE}/config", glob("config/*.yaml") + glob("config/*.rviz")),
        (f"share/{PACKAGE}/config/routes", glob("config/routes/*.yaml")),
        (f"share/{PACKAGE}/config/scenarios", glob("config/scenarios/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Чарнош Євген",
    maintainer_email="student@example.com",
    description="Автономне проходження маршруту БпЛА в Gazebo (варіант 24)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            f"mission_manager = {NODES}.mission_manager:main",
            f"planner = {NODES}.planner:main",
            f"path_follower = {NODES}.path_follower:main",
            f"safety_monitor = {NODES}.safety_monitor:main",
            f"flight_logger = {NODES}.flight_logger:main",
            f"obstacle_spawner = {NODES}.obstacle_spawner:main",
            f"spawn_obstacle = {NODES}.obstacle_spawner:spawn_once",
        ],
    },
)
