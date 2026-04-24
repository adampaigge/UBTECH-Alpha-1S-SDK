from setuptools import setup, find_packages
import os
from glob import glob

package_name = "alpha1s_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/urdf", glob("urdf/*.urdf")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Adam / Supernova Labs",
    maintainer_email="adam@supernovalabs.co.uk",
    description="ROS 2 driver for UBTECH Alpha 1S humanoid robot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "alpha1s_driver = alpha1s_ros2.hardware_interface:main",
        ],
    },
)
