import os
from glob import glob
from setuptools import find_packages, setup

package_name = "resq_mission_manager"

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
    description="Mission finite-state machine coordinating exploration, rescue, and clue resolution. See spec Section 9.2.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # TODO: not yet implemented -- scaffold only.
            # "node_name = resq_mission_manager.module:main",
        ],
    },
)
