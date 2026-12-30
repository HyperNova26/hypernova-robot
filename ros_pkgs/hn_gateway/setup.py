# SPDX-License-Identifier: Apache-2.0
from setuptools import setup

setup(
    name="hn_gateway",
    version="0.1.0",
    packages=["hn_gateway"],
    package_data={"hn_gateway": ["static/*.html", "static/*.css", "static/*.js"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/hn_gateway"]),
        ("share/hn_gateway", ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="HYPERNOVA",
    maintainer_email="hyper.robotics.khu@gmail.com",
    description="Loopback patrol console and browser lease for MOCK and isolated Nav2 SIM.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["console = hn_gateway.__main__:main"]},
)
