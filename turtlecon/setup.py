from setuptools import find_packages
from setuptools import setup

package_name = 'turtlecon'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/colors.yaml']),
        ('share/' + package_name + '/launch', ['launch/waypoints.launch.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Karissa Barbu',
    maintainer_email='karissabarbu2027@u.northwestern.edu',
    description='A Package letting a turtlesim turtle to follow a set of given waypoints',
    license='GPLv3',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'waypoint = turtlecon.waypoint:main',
            'corrupt = turtlecon.corrupt:main',
        ],
    },
)
