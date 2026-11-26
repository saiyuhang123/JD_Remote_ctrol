"""DeepSeek-only voice chain: push-to-talk ASR + LLM brain + DeepSeek TTS.

This replaces `kybot_brain/launch/voice.launch.py` when you do not want the
iFlytek AIUI node in the loop:

    ros2 launch voice_client voice_deepseek.launch.py

Differences from voice.launch.py (which starts brain + robot_aiui):

* `robot_aiui` is NOT started. It is the only component that currently
  subscribes `/tts_text` and plays the answer, so the answer would be silent.
  Hence the brain's `/tts_text` output is remapped to `/tts_say`, which is what
  `audio_player/tts_node` listens on.
* `tts_node` runs with `tts_backend:=deepseek` and falls back to edge-tts then
  espeak-ng if the network or the API fails.

`start_brain`, `start_voice` and `start_speaker` allow the desktop launcher to
start only missing components. Do not start a second copy of a component that is
already running in the same ROS domain.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_KEY_FILE = os.path.expanduser('~/.config/deepseek/api_key')


def generate_launch_description():
    brain_share = get_package_share_directory('kybot_brain')
    brain_params = os.path.join(brain_share, 'config', 'brain.yaml')
    api_key_file = LaunchConfiguration('api_key_file')

    brain = Node(
        package='kybot_brain',
        executable='brain_node',
        name='brain_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_brain')),
        parameters=[brain_params, {
            'end_effector_mode': LaunchConfiguration('end_effector_mode'),
        }],
        # The only consumer of /tts_text was robot_aiui; route it to the
        # player that this launch actually starts.
        remappings=[('/tts_text', '/tts_say')],
    )

    voice = Node(
        package='voice_client',
        executable='voice_client',
        name='voice_client',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_voice')),
        parameters=[{
            'api_key_file': api_key_file,
            'device': LaunchConfiguration('device'),
            'max_record_seconds': LaunchConfiguration('max_record_seconds'),
        }],
    )

    speaker = Node(
        package='audio_player',
        executable='tts_node',
        name='tts_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_speaker')),
        parameters=[{
            'tts_backend': 'deepseek',
            'deepseek_voice_id': LaunchConfiguration('deepseek_voice_id'),
            'deepseek_api_key_file': api_key_file,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_brain', default_value='true',
            description='启动大脑；已有 brain_node 时设为 false'),
        DeclareLaunchArgument(
            'start_voice', default_value='true',
            description='启动语音识别；已有 voice_client 时设为 false'),
        DeclareLaunchArgument(
            'start_speaker', default_value='true',
            description='启动语音播报；已有 tts_node 时设为 false'),
        DeclareLaunchArgument(
            'api_key_file', default_value=DEFAULT_KEY_FILE,
            description='持有 DeepSeek API Key 的文件（仓库外，权限 600）'),
        DeclareLaunchArgument(
            'device', default_value='plughw:1,0',
            description='arecord 采集设备；先用 voice_selftest --list-devices 确认'),
        DeclareLaunchArgument(
            'max_record_seconds', default_value='60.0',
            description='单次录音上限（ASR 硬上限 120 秒）'),
        DeclareLaunchArgument(
            'deepseek_voice_id', default_value='stella',
            choices=['stella', 'tide'],
            description='TTS 音色：stella 女声 / tide 男声'),
        DeclareLaunchArgument(
            'end_effector_mode', default_value='twofinger',
            choices=['twofinger', 'softtouch', 'linkerhand', 'polish'],
            description='实际安装末端，传给 brain_node'),
        brain, voice, speaker,
    ])
