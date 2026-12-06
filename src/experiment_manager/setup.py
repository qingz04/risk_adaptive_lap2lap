from glob import glob

from setuptools import setup

package_name = "experiment_manager"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/scripts", glob("scripts/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="qingz",
    maintainer_email="qingz@example.com",
    description="lap2lap: run lifecycle and launch files",
    license="MIT",
    entry_points={"console_scripts": ["flag_constraint_node = experiment_manager.flag_constraint_node:main"]},
)
