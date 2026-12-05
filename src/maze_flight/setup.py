from glob import glob

from setuptools import find_packages, setup

package_name = "maze_flight"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.rviz")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="student",
    maintainer_email="student@example.com",
    description="Autonomous drone flight through a maze with Dijkstra path planning",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "planner_node = maze_flight.planner_node:main",
            "mission_node = maze_flight.mission_node:main",
            "obstacle_spawner = maze_flight.obstacle_spawner:main",
            "spawn_obstacle = maze_flight.obstacle_spawner:spawn_static",
        ],
    },
)
