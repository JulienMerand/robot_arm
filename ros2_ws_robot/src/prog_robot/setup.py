from glob import glob

from setuptools import setup

package_name = "prog_robot"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Julien MERAND",
    maintainer_email="julien.merand42@gmail.com",
    description="Launch files and tools of the robot arm (simulation and real robot)",
    license="BSD",
    entry_points={
        "console_scripts": [
            "motors = prog_robot.motors:main",
            "scene = prog_robot.scene:main",
            "go_to = prog_robot.go_to:main",
            "encoder_ghost = prog_robot.encoder_ghost:main",
        ],
    },
)
