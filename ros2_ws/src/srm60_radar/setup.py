from setuptools import setup, find_packages

package_name = 'srm60_radar'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/radar.launch.py']),
        ('share/' + package_name + '/config', ['config/radar.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='neardi',
    maintainer_email='user@example.com',
    description='SRM60RW20 mmWave radar ROS2 driver with UDP bridge',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'radar_node = srm60_radar.radar_node:main',
            'parser_selftest = srm60_radar.parser:selftest_main',
        ],
    },
)
