from glob import glob
from setuptools import find_packages, setup

package_name = 'kybot_grasp'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.json')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config', glob('config/*.png')),
        ('share/' + package_name + '/models', glob('models/*.pt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='dev@example.com',
    description='KYBOT Elite CS66 grasping with automatic gripper detection',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'kybot_grasp_manager = kybot_grasp.manager:main',
            'yolo_grasp = kybot_grasp.yolo_grasp:main',
            'yolo_grasp_perception = kybot_grasp.yolo_grasp_perception:main',
            'handeye_aruco = kybot_grasp.handeye_aruco:main',
            'handeye_export = kybot_grasp.handeye_export:main',
            'joint_jog_gui = kybot_grasp.joint_jog_gui:main',
        ],
    },
)
