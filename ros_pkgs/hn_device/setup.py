# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors

from setuptools import find_packages, setup

package_name = 'hn_device'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hyojun03',
    maintainer_email='kgywns03@gmail.com',
    description='장치 연동 노드(뼈대)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'device_node = hn_device.node:main',
        ],
    },
)
