import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mocap_to_px4'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'pyquaternion'],
    zip_safe=True,
    maintainer='rnunna1',
    maintainer_email='rnunna1@jh.edu',
    description='Publishes mocap visual odometry messages to PX4.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mocap_to_px4 = mocap_to_px4.mocap_to_px4:main',
        ],
    },
)
