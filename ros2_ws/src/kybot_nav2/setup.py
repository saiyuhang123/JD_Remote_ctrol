from glob import glob
from setuptools import find_packages, setup

package_name = 'kybot_nav2'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config/kybot', glob('config/kybot/*.yaml')),
        ('share/' + package_name + '/config/kybot/cartographer', glob('config/kybot/cartographer/*.lua')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='dev@example.com',
    description='KYBOT YHS FAST-LIO, SLAM Toolbox, Cartographer and Nav2 integration',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'kybot_cmd_vel_bridge = kybot_nav2.kybot_cmd_vel_bridge:main',
            'ptz_patrol = kybot_nav2.ptz_patrol:main',
        ],
    },
)
