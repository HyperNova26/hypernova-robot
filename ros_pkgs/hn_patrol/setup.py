# SPDX-License-Identifier: Apache-2.0
from setuptools import setup

setup(
    name="hn_patrol", version="0.1.0", packages=["hn_patrol"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/hn_patrol"]),
        ("share/hn_patrol", ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    maintainer="HYPERNOVA",
    maintainer_email="hyper.robotics.khu@gmail.com",
    description="Single-robot mission scheduling and approved-path execution in MOCK and SIM.",
    license="Apache-2.0",
)
