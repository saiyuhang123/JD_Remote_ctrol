from glob import glob

from setuptools import setup

setup(
    name='voice_client',
    version='0.1.0',
    packages=['voice_client'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/voice_client']),
        ('share/voice_client', ['package.xml', 'README.md']),
        ('share/voice_client/scripts', ['scripts/voice_selftest.py']),
        ('share/voice_client/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='dev@example.com',
    description='DeepSeek push-to-talk voice input for ROS 2',
    license='Proprietary',
    entry_points={'console_scripts': [
        'voice_client = voice_client.node:main',
        'voice_selftest = voice_client.selftest:main',
    ]},
)
