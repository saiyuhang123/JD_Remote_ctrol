"""ROS 2 adapter for the standalone PTT controller."""
import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .api import DEFAULT_API_BASE, record_seconds, request_timeout, resolve_api_key
from .recording import PttController


class VoiceClient(Node):
    def __init__(self):
        super().__init__('voice_client')
        defaults = {
            'api_key': '', 'api_key_file': '', 'api_base': DEFAULT_API_BASE,
            'device': 'plughw:1,0', 'max_record_seconds': 60.0,
            'request_timeout_sec': 90.0, 'publish_to_brain': True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        values = {name: self.get_parameter(name).value for name in defaults}
        seconds = record_seconds(values['max_record_seconds'])
        if seconds != float(values['max_record_seconds']):
            self.get_logger().warn('max_record_seconds 已限制为 110 秒')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(String, '/voice/status', qos)
        self._brain_pub = self.create_publisher(String, '/brain_text', 10)
        self._publish_to_brain = bool(values['publish_to_brain'])
        self._controller = PttController(
            device=values['device'], max_seconds=seconds,
            key_provider=lambda: resolve_api_key(values['api_key'], values['api_key_file']),
            api_base=values['api_base'], timeout=request_timeout(values['request_timeout_sec']),
            status=self._status, publish_text=self._publish_text,
        )
        self.create_subscription(String, '/voice/ptt', self._on_ptt, 10)
        self._status('idle', '', '等待录音：向 /voice/ptt 发送 start / stop / toggle')

    def _on_ptt(self, message):
        self._controller.command(message.data)

    def _status(self, state, text='', detail=''):
        self._status_pub.publish(String(data=json.dumps(
            {'state': state, 'text': text, 'detail': detail}, ensure_ascii=False)))
        if state == 'error':
            self.get_logger().error(detail)
        else:
            self.get_logger().info(detail or state)

    def _publish_text(self, text):
        if self._publish_to_brain:
            self._brain_pub.publish(String(data=text))

    def destroy_node(self):
        self._controller.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VoiceClient()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
