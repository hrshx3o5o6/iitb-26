import os
from glob import glob
from setuptools import find_packages, setup

package_name = "resq_exploration"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TODO: set maintainer",
    maintainer_email="todo@example.com",
    description="Frontier-based exploration: selects Nav2 goals from the occupancy grid. See spec Section 5.2.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # TODO: not yet implemented -- scaffold only.
            # "node_name = resq_exploration.module:main",
        ],
    },
)
