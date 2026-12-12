from glob import glob

from setuptools import find_packages, setup

package_name = "p3at_rooms_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="gabriel",
    description="Salas encadeadas procedurais com dois P3AT no Gazebo Harmonic",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "episode_manager = p3at_rooms_sim.episode_manager:main",
            "teleop = p3at_rooms_sim.teleop_terminal:main",
            "send_cmd = p3at_rooms_sim.send_cmd:main",
            "follower_pd = p3at_rooms_sim.follower_pd:main",
            "preview_rooms = p3at_rooms_sim.preview:main",
            "p3at_sdf = p3at_rooms_sim.robot_sdf:main",
        ],
    },
)
