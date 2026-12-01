"""Keep TF and high-rate odometry reception independent of patrol executor workers."""
import threading
import uuid

from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

_IGNORED_TF_PREFIXES = ('cs66_',)


def _is_ignored_frame(frame_id: str) -> bool:
    name = frame_id.lstrip('/')
    return any(name.startswith(prefix) for prefix in _IGNORED_TF_PREFIXES)


class TfFeedback:
    def __init__(self, parent, extra_subscriptions=()):
        self.node = Node('patrol_tf_'+uuid.uuid4().hex[:10], context=parent.context,
                         use_global_arguments=False, namespace=parent.get_namespace(),
                         enable_rosout=False, start_parameter_services=False,
                         parameter_overrides=[Parameter('use_sim_time', value=parent.get_parameter('use_sim_time').value)])
        self.buffer = Buffer()
        tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)
        tf_static_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._subs = [
            self.node.create_subscription(TFMessage, '/tf', self._on_tf, tf_qos),
            self.node.create_subscription(TFMessage, '/tf_static', self._on_tf_static, tf_static_qos),
        ]
        for msg_type, topic, callback, qos in extra_subscriptions:
            self._subs.append(self.node.create_subscription(msg_type, topic, callback, qos))
        self.executor = SingleThreadedExecutor(context=parent.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, name='patrol-tf-feedback', daemon=True)
        self.thread.start()
        self.closed = False

    def _on_tf(self, msg: TFMessage) -> None:
        for tr in msg.transforms:
            if _is_ignored_frame(tr.header.frame_id) or _is_ignored_frame(tr.child_frame_id):
                continue
            self.buffer.set_transform(tr, 'default_authority')

    def _on_tf_static(self, msg: TFMessage) -> None:
        for tr in msg.transforms:
            if _is_ignored_frame(tr.header.frame_id) or _is_ignored_frame(tr.child_frame_id):
                continue
            self.buffer.set_transform_static(tr, 'default_authority')

    def _spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        for sub in self._subs:
            self.node.destroy_subscription(sub)
        self._subs.clear()
        self.node.destroy_node()
