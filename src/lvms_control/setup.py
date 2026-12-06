from glob import glob
from setuptools import setup

package_name = "lvms_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/data", glob("data/*.csv")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="qingz",
    maintainer_email="qingz@example.com",
    description="Minimal LVMS path follower for PAIRSim",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lvms_follower = lvms_control.follower:main",
        ],
    },
)
