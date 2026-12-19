from setuptools import find_packages, setup

package_name = "uav_launch_manager"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Autonomous Intercept Drone",
    maintainer_email="user@example.com",
    description="Gazebo rail release and PX4 moving-transition manager.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "rocket_launch_manager = uav_launch_manager.launch_manager:main",
        ],
    },
)
