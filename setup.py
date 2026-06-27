from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ur3_palletizing'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lisandro',
    maintainer_email='grupo@uem.es',
    description='Paletizado parametrizable con UR3 / UR30 sobre MoveIt2.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'palletizing_node = ur3_palletizing.palletizing_node:main',
            'pattern_demo = ur3_palletizing.pattern_generator:main',
        ],
    },
)
