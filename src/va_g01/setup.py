from glob import glob
import os
from setuptools import find_packages, setup

package_name = "va_g01"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="VA Grupo 01",
    maintainer_email="g01@ua.pt",
    description="Perceção LiDAR 3D (Velodyne VLP-16) para o ATLASCAR2",
    license="MIT",
    entry_points={
        "console_scripts": [
            "perception_node = va_g01.nodes.perception_node:main",
            "visualization_node = va_g01.nodes.visualization_node:main",
            "calibration_ground = va_g01.nodes.calibration_ground:main",
        ],
    },
)
