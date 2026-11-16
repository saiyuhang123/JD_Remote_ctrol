#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool
from yhs_can_interfaces.msg import CtrlCmd, IoCmd

GEAR_DISABLE = 0
GEAR_P = 1
GEAR_R = 2
GEAR_N = 3
GEAR_D = 4


def steering_degrees(linear, angular, wheel_base, maximum):
    if abs(linear) <= 1e-9:
        return 0.0
    steering = math.degrees(math.atan(wheel_base * angular / linear))
    return max(-maximum, min(maximum, steering))


class KybotCmdVelBridge(Node):
    def __init__(self):
        super().__init__('kybot_cmd_vel_bridge')
        self.wheel_base = self.declare_parameter('wheel_base', 0.6).value
        self.max_steering = self.declare_parameter('max_steering', 45.0).value
        self.max_velocity = self.declare_parameter('max_velocity', 0.5).value
        self.timeout = self.declare_parameter('cmd_vel_timeout', 0.5).value
        self.deadband = self.declare_parameter('velocity_deadband', 0.01).value
        rate = self.declare_parameter('control_rate', 100.0).value
        if min(self.wheel_base, self.max_steering, self.max_velocity, self.timeout, rate) <= 0:
            raise ValueError('KYBOT 控制桥的轴距、限幅、超时和频率必须为正数')
        self.ctrl_pub = self.create_publisher(CtrlCmd, 'ctrl_cmd', 1)
        self.io_pub = self.create_publisher(IoCmd, 'io_cmd', 1)
        self.stop_pub = self.create_publisher(Bool, '/emergency_stop', 10)
        self.use_twist_mux = self.declare_parameter('use_twist_mux', False).value
        self.create_subscription(Twist, '/cmd_vel', self.receive_auto, 10)
        if not self.use_twist_mux:
            self.create_subscription(Twist, '/cmd_vel_teleop', self.receive_teleop, 10)
        self.create_subscription(Bool, '/emergency_stop', self.receive_stop, 10)
        self.auto_command = None
        self.teleop_command = None
        self.estopped = True
        self.activated = False
        self.timer = self.create_timer(1.0 / rate, self.update)
        self.publish_stop()
        self.get_logger().info('KYBOT YHS 控制桥已启动；默认急停，等待解除急停和速度指令')

    def receive_auto(self, msg):
        self.auto_command = (msg, time.monotonic())

    def receive_teleop(self, msg):
        self.teleop_command = (msg, time.monotonic())

    def receive_stop(self, msg):
        requested = bool(msg.data)
        changed = requested != self.estopped
        if changed:
            self.auto_command = None
            self.teleop_command = None
        self.estopped = requested
        if requested:
            self.publish_zero()
        if changed:
            self.publish_stop()

    def publish_stop(self):
        self.stop_pub.publish(Bool(data=self.estopped))

    def publish_zero(self):
        self.publish_control(GEAR_N, 0.0, 0.0, False)

    def publish_control(self, gear, velocity, steering, enable):
        command = CtrlCmd()
        command.ctrl_cmd_gear = gear
        command.ctrl_cmd_velocity = float(velocity)
        command.ctrl_cmd_steering = float(steering)
        self.ctrl_pub.publish(command)
        io = IoCmd()
        io.io_cmd_enable = enable
        self.io_pub.publish(io)

    def selected_command(self):
        now = time.monotonic()
        teleop = self.teleop_command
        if teleop is not None and now - teleop[1] <= self.timeout:
            return teleop[0]
        auto = self.auto_command
        if auto is not None and now - auto[1] <= self.timeout:
            return auto[0]
        return None

    def update(self):
        if self.estopped:
            if self.activated:
                self.publish_zero()
            self.activated = False
            return
        command = self.selected_command()
        if command is None:
            if self.activated:
                self.publish_zero()
            self.activated = False
            return
        linear = max(-self.max_velocity, min(self.max_velocity, command.linear.x))
        steering = steering_degrees(linear, command.angular.z, self.wheel_base, self.max_steering)
        if linear > self.deadband:
            gear, velocity = GEAR_D, linear
        elif linear < -self.deadband:
            gear, velocity = GEAR_R, -linear
        else:
            gear, velocity, steering = GEAR_N, 0.0, 0.0
        self.publish_control(gear, velocity, steering, True)
        self.activated = True


def main(args=None):
    rclpy.init(args=args)
    node = KybotCmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.estopped = True
        node.publish_zero()
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
