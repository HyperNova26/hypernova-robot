# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
from setuptools import setup

PKG = "hn_record"

setup(
    name=PKG,
    version="0.1.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PKG}"]),
        (f"share/{PKG}", ["package.xml", "README.md"]),
        (f"share/{PKG}/launch", ["launch/test_alone.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="HYPERNOVA",
    maintainer_email="hyper.robotics.khu@gmail.com",
    description="실행 환경·기록 관리 노드(뼈대)",
    license="Apache-2.0",
    entry_points={"console_scripts": [f"record_node = {PKG}.node:main", f"fake_inputs = {PKG}.fake_inputs:main"]},
)
