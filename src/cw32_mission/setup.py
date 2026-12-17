from setuptools import setup

NODES = ["mission_manager", "planner", "path_follower", "flight_interface", "monitor",
         "mission_logger", "obstacle_spawner"]

setup(
    name="cw32_mission",
    version="0.1.0",
    packages=["cw32_mission"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/cw32_mission"]),
        ("share/cw32_mission", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    license="MIT",
    entry_points={"console_scripts": [f"{n} = cw32_mission.{n}:main" for n in NODES]},
)
