from glob import glob
from setuptools import find_packages, setup

package_name = "uav_rocket_vision_png"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Autonomous Intercept Drone",
    maintainer_email="user@example.com",
    description="Vision PNG hand-off controller for a rocket tailsitter.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "rocket_vision_png = uav_rocket_vision_png.rocket_vision_png:main",
        ],
    },
)
