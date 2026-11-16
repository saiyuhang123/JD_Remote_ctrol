import importlib.util
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from yhs_can_interfaces.msg import CtrlCmd, IoCmd


SCRIPT = Path(__file__).resolve().parents[1]/'kybot_nav2/kybot_cmd_vel_bridge.py'
spec = importlib.util.spec_from_file_location('kybot_cmd_vel_bridge', SCRIPT)
bridge_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module=bridge_module)


def test_control_bridge_releases_moves_and_estops_without_can_hardware():
    rclpy.init()
    bridge = None
    fixture = None
    executor = SingleThreadedExecutor()
    try:
        bridge = bridge_module.KybotCmdVelBridge()
        fixture = Node('kybot_bridge_test_fixture')
        commands = []
        io_states = []
        fixture.create_subscription(CtrlCmd, '/ctrl_cmd', lambda msg: commands.append(msg), 10)
        fixture.create_subscription(IoCmd, '/io_cmd', lambda msg: io_states.append(msg), 10)
        stop_pub = fixture.create_publisher(Bool, '/emergency_stop', 10)
        teleop_pub = fixture.create_publisher(Twist, '/cmd_vel_teleop', 10)
        executor.add_node(bridge)
        executor.add_node(fixture)

        def spin_until(predicate, timeout=3.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
                if predicate():
                    return True
            return False

        assert spin_until(lambda: stop_pub.get_subscription_count() > 0 and
                          bridge.stop_pub.get_subscription_count() > 0)
        stop_pub.publish(Bool(data=False))
        assert spin_until(lambda: not bridge.estopped)

        command = Twist()
        command.linear.x = 0.2
        command.angular.z = 0.2

        def send_command():
            teleop_pub.publish(command)
            return bool(commands and io_states and io_states[-1].io_cmd_enable and
                        abs(commands[-1].ctrl_cmd_velocity - 0.2) < 1e-6 and
                        commands[-1].ctrl_cmd_gear == bridge_module.GEAR_D)

        assert spin_until(send_command)
        assert commands[-1].ctrl_cmd_steering > 0
        assert io_states[-1].io_cmd_enable

        stop_pub.publish(Bool(data=True))
        assert spin_until(lambda: bridge.estopped and io_states and not io_states[-1].io_cmd_enable)
        assert commands[-1].ctrl_cmd_gear == bridge_module.GEAR_N
        assert commands[-1].ctrl_cmd_velocity == 0.0
    finally:
        if bridge is not None:
            executor.remove_node(bridge)
            bridge.destroy_node()
        if fixture is not None:
            executor.remove_node(fixture)
            fixture.destroy_node()
        rclpy.shutdown()
