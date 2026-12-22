from glob import glob
import os
from setuptools import setup

package_name = 'person_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chassis-dev',
    maintainer_email='dev@local.invalid',
    description='Visual person following node for Orbbec Gemini 305 and chassis_driver.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'person_follower_node = person_follower.follower_node:main',
        ],
    },
)
