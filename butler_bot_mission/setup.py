from setuptools import find_packages, setup
import os

package_name = 'butler_bot_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), ['launch/butler_mission.launch.py']),
        (os.path.join('share', package_name, 'config'), ['config/waypoints.yaml', 'config/butler_mission.xml']),
        (os.path.join('share', package_name, 'www'), ['www/index.html']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='marieswaran',
    maintainer_email='marieswaran.cumbum369@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'butler_mission_bt = butler_bot_mission.butler_mission_bt:main',
            'butler_nav_manager = butler_bot_mission.butler_nav_manager:main',
        ],
    },
)
