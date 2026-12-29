from setuptools import find_packages, setup

package_name = 'sorting_cell_perception'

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
            'cube_detector = sorting_cell_perception.cube_detector:main',
        ],
    },
)
