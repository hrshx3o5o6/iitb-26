import os
from glob import glob

from setuptools import find_packages, setup

package_name = "resq_rescue_adapter"

data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
]
for folder in ['config']:
    files = [f for f in glob(os.path.join(folder, "*")) if os.path.isfile(f)]
    if files:
        data_files.append((os.path.join("share", package_name, folder), files))

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RESQ team",
    maintainer_email="kayalanubhav14@gmail.com",
    description="Rescue confirmation boundary (labelled local simulation adapter) and clue release gate.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": ['adapter_node = resq_rescue_adapter.adapter_node:main']},
)
