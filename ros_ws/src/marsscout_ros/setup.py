from glob import glob

from setuptools import setup

package = "marsscout_ros"

setup(
    name=package,
    version="0.1.0",
    license="MIT",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml"]),
        (f"share/{package}/launch", glob("launch/*.launch.py")),
        (f"share/{package}/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            f"mission = {package}.mission_node:main",
            f"rover_driver = {package}.rover_driver:main",
            f"helicopter_pilot = {package}.helicopter_pilot:main",
        ],
    },
)
