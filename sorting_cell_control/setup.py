
from setuptools import find_packages, setup

package_name = 'sorting_cell_control'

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
    maintainer='aleesha',
    maintainer_email='aleeshaaphilip2004@gmail.com',
    description='Part of the UR5e vision-guided sorting cell',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'move_to_poses = sorting_cell_control.move_to_poses:main',
            'go_to_detection = sorting_cell_control.go_to_detection:main',
            'gripper_tool = sorting_cell_control.gripper:main',
            'reset_cubes = sorting_cell_control.reset_cubes:main',
            'pick_and_place = sorting_cell_control.pick_and_place:main',
        ],
    },
)
