import json
import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from kybot_grasp.grippers import create_gripper


class GripperManager(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__('kybot_grasp_manager', parameter_overrides=parameter_overrides)
        self.declare_parameter('probe_timeout_sec', 8.0)
        self.declare_parameter('auto_probe', True)
        self.declare_parameter('target_class', 'apple')
        self.declare_parameter('end_effector', 'auto')
        self.declare_parameter('perception_mode', 'auto')
        self.selected = ''
        self.detected_grippers = ()
        self.message = '等待末端自动检测'
        self.busy = False
        self.processes = {}
        self.task_processes = []
        self._worker = None
        self._lock = threading.RLock()
        self._closing = False
        self.status_pub = self.create_publisher(String, '/kybot_grasp/status', 10)
        self.create_service(Trigger, '/kybot_grasp/start', self.start_callback)
        self.create_service(Trigger, '/kybot_grasp/stop', self.stop_callback)
        self.create_timer(0.5, self.publish_status)
        if self.get_parameter('auto_probe').value:
            self.start_probe()

    def publish_status(self):
        with self._lock:
            ready = bool(self.selected) and not self.busy and self.services_ready()
            payload = {'selected': self.selected, 'busy': self.busy,
                       'detected_grippers': self.detected_grippers,
                       'ready': ready,
                       'message': self.message,
                       'task_running': ready or any(process.poll() is None for process in self.task_processes)}
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def services_ready(self):
        services = {name for name, _ in self.get_service_names_and_types()}
        if self.selected == 'polish':
            return ({'/elite_polish/run', '/elite_polish/cancel', '/elite_polish/home'} <= services
                    and self.count_subscribers('/elite_forceapp_cmd') > 0
                    and self.count_publishers('/elite_forceapp_cmd_result') > 0)
        return {'/yolo_grasp/grasp_hold', '/yolo_grasp/status'} <= services

    def start_callback(self, _request, response):
        with self._lock:
            if self.busy or (self._worker is not None and self._worker.is_alive()):
                response.success = False
                response.message = '末端检测或启动正在进行'
                return response
            if self.selected:
                response.success = True
                response.message = '已选择末端：' + self.selected
                return response
            self._closing = False
            self.start_probe()
        response.success = True
        response.message = '已开始末端自动检测'
        return response

    def stop_callback(self, _request, response):
        self.stop_all()
        response.success = True
        response.message = '已停止本管理器启动的末端控制进程'
        return response

    def start_probe(self):
        with self._lock:
            if self._closing or self.busy or self.selected:
                return
            self.detected_grippers = ()
            self.busy = True
            self.message = '正在检测末端'
            self._worker = threading.Thread(target=self.probe, daemon=True)
            self._worker.start()

    def start_process(self, key, command):
        if key in self.processes and self.processes[key].poll() is None:
            return self.processes[key]
        process = subprocess.Popen(command, start_new_session=True)
        self.processes[key] = process
        return process

    def stop_process(self, process):
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=3.0)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=2.0)

    def node_present(self, name):
        return name in self.get_node_names()

    def ensure_driver(self, name):
        if name == 'linkerhand':
            if self.node_present('linker_hand_sdk'):
                return None
            return self.start_process(name, ['ros2', 'launch', 'linker_hand_ros2_sdk',
                                             'linker_hand.launch.py', 'initialize_hand:=false'])
        if name == 'two_finger':
            if self.node_present('Gripper_control'):
                return None
            return self.start_process(name, ['ros2', 'run', 'inspire_gripper', 'Gripper_control_node'])
        if name == 'soft_touch':
            if self.node_present('gripper_server'):
                return None
            return self.start_process(name, ['ros2', 'launch', 'gripper_control', 'soft_touch.launch.py'])
        raise ValueError(name)

    def wait_detected(self, gripper) -> bool | None:
        deadline = time.monotonic() + float(self.get_parameter('probe_timeout_sec').value)
        while not self._closing:
            detected = gripper.detect()
            if detected is not None:
                return detected
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(0.5, remaining))
        return None

    def probe(self):
        detected = []
        soft_touch_probe_error = ''
        try:
            mode = str(self.get_parameter('end_effector').value)
            names = {'auto': ('linkerhand', 'two_finger', 'soft_touch'), 'polish': ()}.get(mode, (mode,))
            for name in names:
                with self._lock:
                    if self._closing:
                        return
                    self.message = ('正在短时试压，检测柔触三指气爪'
                                    if name == 'soft_touch' else '正在检测：' + name)
                    process = self.ensure_driver(name)
                gripper = create_gripper(name, self)
                present = self.wait_detected(gripper)
                if present:
                    detected.append(name)
                    self.get_logger().info(f'夹爪响应正常：{name}')
                else:
                    if name == 'soft_touch' and present is None:
                        soft_touch_probe_error = gripper.last_error or '控制盒未返回试压结果'
                    with self._lock:
                        if self._closing:
                            return
                        self.stop_process(process)
                        self.processes.pop(name, None)
                    self.get_logger().warn(f'未检测到夹爪：{name}')
            with self._lock:
                if self._closing:
                    return
                self.detected_grippers = tuple(detected)
                if len(detected) == 1:
                    self.selected = detected[0]
                    self.message = '已识别并选择：' + self.selected
                elif len(detected) > 1:
                    self.message = '末端冲突，多个夹爪同时响应：' + '、'.join(detected)
                    for process in self.processes.values():
                        self.stop_process(process)
                    self.processes.clear()
                elif soft_touch_probe_error:
                    self.message = '柔触试压未完成：' + soft_touch_probe_error
                elif mode in ('auto', 'polish'):
                    self.selected = 'polish'
                    self.message = ('检测完成，未识别到夹爪，已选择打磨头'
                                    if mode == 'auto' else '已选择打磨头')
                else:
                    self.message = '未检测到夹爪响应，请检查供电、接口和驱动'
                if self.selected and mode != 'polish':
                    self.start_tasks()
                self.busy = False
        except Exception as error:
            with self._lock:
                if self._closing:
                    return
                self.busy = False
                self.message = '夹爪检测异常：' + str(error)
            self.get_logger().error(self.message)
        finally:
            if rclpy.ok():
                self.publish_status()

    def start_tasks(self):
        with self._lock:
            if self._closing or not self.selected:
                return
            name = self.selected
            if name == 'polish':
                tasks = []
                if not self.node_present('ysURForceAppControl'):
                    tasks.append(self.start_process('polish_core', ['ros2', 'launch',
                        'elite_polish_app', 'elite_polish.launch.py', 'interactive:=false']))
                if not self.node_present('elite_polish_bridge'):
                    tasks.append(self.start_process('polish_bridge', ['ros2', 'run',
                        'kybot_brain', 'polish_bridge']))
                self.task_processes = tasks
                return
            target = str(self.get_parameter('target_class').value)
            rgbd = self.get_parameter('perception_mode').value == 'rgbd'
            perception_mode = 'linkerhand' if rgbd or name == 'linkerhand' else 'two_finger'
        self.start_process('perception', ['ros2', 'run', 'kybot_grasp', 'yolo_grasp_perception',
                                          '--target-class', target, '--mode', perception_mode])
        self.start_process('grasp_main', ['ros2', 'run', 'kybot_grasp', 'yolo_grasp',
                                          '--gripper', name, '--target-class', target, '--headless'])
        self.task_processes = [self.processes['perception'], self.processes['grasp_main']]

    def stop_all(self):
        with self._lock:
            self._closing = True
            self.selected = ''
            self.detected_grippers = ()
            self.busy = False
            self.message = '末端系统已停止'
            processes = list(self.processes.values())
            self.processes.clear()
            self.task_processes.clear()
        for process in reversed(processes):
            self.stop_process(process)
        if rclpy.ok():
            self.publish_status()

    def destroy_node(self):
        self.stop_all()
        super().destroy_node()


def main():
    rclpy.init()
    node = GripperManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
