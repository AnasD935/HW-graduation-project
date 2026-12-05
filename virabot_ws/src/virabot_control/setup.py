
from setuptools import find_packages, setup

package_name = 'virabot_control'

setup(
    name=package_name,

    version='0.0.0',

    packages=find_packages(
        exclude=['test']
    ),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],

    package_data={
        '': ['py.typed']
    },

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='anas',

    maintainer_email='anas@todo.todo',

    description=(
        'ViraBot ROS 2 control and '
        'autonomous navigation'
    ),

    license='TODO: License declaration',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={
        'console_scripts': [

            'esp32_bridge = '
            'virabot_control.esp32_bridge:main',

            'webots_bridge = '
            'virabot_control.webots_bridge:main',

            'motion_controller = '
            'virabot_control.motion_controller:main',

            'obstacle_avoidance = '
            'virabot_control.obstacle_avoidance:main',

        ],
    },
)
