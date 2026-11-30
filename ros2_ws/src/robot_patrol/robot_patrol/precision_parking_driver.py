"""Use Nav2 for the approach, then finish a patrol stop at its taught pose."""

import math

from patrol_interfaces.action import PrecisionPark
from rclpy.action import ActionClient

from .engine import STATE_SETTLING
from .models import ARM_POINT_ACTION_LABELS, point_action
from .nav2_client import Nav2Driver, yaw_to_quaternion


class PrecisionParkingDriver(Nav2Driver):
    def __init__(self, node, *, approach_distance=1.5, callback_group=None, **kwargs):
        super().__init__(node, callback_group=callback_group, **kwargs)
        self.approach_distance = float(approach_distance)
        self.parking = ActionClient(
            node, PrecisionPark, '/precision_parking/park', callback_group=callback_group,
        )
        self._parking_phase = False

    @property
    def current_nav_goal_id(self):
        # The guard inspects /navigate_to_pose UUIDs. Parking uses a different action.
        return '' if self._parking_phase else super().current_nav_goal_id

    @staticmethod
    def _uses_parking(step):
        action = point_action(step)
        return action == 'photo' or action in ARM_POINT_ACTION_LABELS

    def prepare_goal(self, step, goal, flags):
        if self._uses_parking(step):
            goal.pose.pose.position.x -= self.approach_distance * math.cos(step.yaw)
            goal.pose.pose.position.y -= self.approach_distance * math.sin(step.yaw)
        return super().prepare_goal(step, goal, flags)

    def navigate(self, step, flags, status_cb):
        self._parking_phase = False
        if not self._uses_parking(step):
            return super().navigate(step, flags, status_cb)
        if not self.parking.wait_for_server(timeout_sec=0.5):
            self.last_error = '精准停车节点未就绪'
            return 'PARKING_NOT_READY'
        state = super().navigate(step, flags, status_cb)
        if state != 'SUCCEEDED':
            return state
        if flags.cancel_requested:
            return 'CANCELED'
        if flags.pause_requested:
            return 'PAUSED'

        self._parking_phase = True
        goal = PrecisionPark.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(step.x)
        goal.pose.pose.position.y = float(step.y)
        goal.pose.pose.orientation = yaw_to_quaternion(float(step.yaw))
        status_cb(state=STATE_SETTLING, current_point_name=step.point_name,
                  message='已到预停靠位，等待停稳并接管精停')

        def feedback(message):
            if not flags.cancel_requested and not flags.pause_requested:
                status_cb(state=STATE_SETTLING, current_point_name=step.point_name,
                          message='精停。' + message.feedback.message)

        sent = self.parking.send_goal_async(goal, feedback_callback=feedback)
        state = self._run_goal(sent, flags, status_cb)
        if state == 'SUCCEEDED':
            if flags.cancel_requested:
                return 'CANCELED'
            if flags.pause_requested:
                return 'PAUSED'
        if state in ('SUCCEEDED', 'CANCELED', 'PAUSED'):
            return state
        return 'PARKING_' + state

    def settle(self, step, flags, status_cb):
        state, pose = super().settle(step, flags, status_cb)
        if state == 'OK' and self._uses_parking(step) and not self._within_resume_tolerances(step, pose):
            self.last_error = '精停后复核超出目标容差（10 cm、5°）'
            return 'PARKING_OFF_POINT', pose
        return state, pose

    def _settle_speed_limits(self, step):
        if self._uses_parking(step):
            return 0.015, 0.03
        return super()._settle_speed_limits(step)

    def _resume_tolerances(self, step):
        if self._uses_parking(step):
            return 0.10, math.radians(5.0)
        return super()._resume_tolerances(step)

    def close(self):
        self.parking.destroy()
        self.client.destroy()
