from setuptools import setup

package_name = "speed_optimizer"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="qingz",
    maintainer_email="qingz@example.com",
    description="lap2lap: speed_optimizer",
    license="MIT",
    entry_points={
        "console_scripts": [
            "optimizer_node = speed_optimizer.optimizer_node:main",
        ],
    },
)
