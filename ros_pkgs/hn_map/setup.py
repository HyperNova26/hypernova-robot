# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
from glob import glob

from setuptools import setup

PKG = "hn_map"

setup(
    name=PKG,
    version="0.1.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PKG}"]),
        (f"share/{PKG}", ["package.xml", "README.md"]),
        (f"share/{PKG}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="HYPERNOVA",
    maintainer_email="hyper.robotics.khu@gmail.com",
    description="지도관리 노드(뼈대)",
    license="Apache-2.0",
    entry_points={"console_scripts": [f"map_node = {PKG}.node:main"]},
)
