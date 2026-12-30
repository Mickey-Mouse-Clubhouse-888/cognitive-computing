import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'navichair_cognitive'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tiong Tiew Cheng',
    maintainer_email='tiongtiewcheng@graduate.utm.my',
    description='Cognitive AI reasoning engine (Fuzzy Logic + Rule-Based) for NaviChair AI',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cognitive_node = navichair_cognitive.cognitive_node:main',
            'auto_explorer = navichair_cognitive.auto_explorer:main',
        ],
    },
)
