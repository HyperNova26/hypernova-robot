# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
from glob import glob

from setuptools import setup

PKG = "hn_lio_bridge"

setup(
    name=PKG,
    version="0.1.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PKG}"]),
        (f"share/{PKG}", ["package.xml", "README.md"]),
        (f"share/{PKG}/launch", glob("launch/*.launch.py")),
        (f"share/{PKG}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="HYPERNOVA",
    maintainer_email="hyper.robotics.khu@gmail.com",
    description="Super-LIO 출력을 Nav2 계약(pair360_map → odom → trunk, /odom)으로 잇는 노드와 launch",
    license="Apache-2.0",
    entry_points={"console_scripts": [f"lio_bridge = {PKG}.bridge_node:main"]},
)
