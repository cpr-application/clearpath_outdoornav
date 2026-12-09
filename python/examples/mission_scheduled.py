#!/usr/bin/env python3
from datetime import datetime, timedelta

from action_msgs.msg import GoalStatus
from clearpath_config.common.utils.yaml import read_yaml
from clearpath_navigation_msgs.action import ExecuteMission
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

LOGGING_NAME = 'MissionScheduled'
ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: Enter the mission and map UUIDs and the daily local time (24-hour clock).
MISSION_ID = ''
MAP_ID = ''
SCHEDULED_HOUR = 9
SCHEDULED_MINUTE = 0


class MissionScheduled(Node):

    def __init__(self, namespace):
        if not MISSION_ID or not MAP_ID:
            raise ValueError('Set MISSION_ID and MAP_ID before running the scheduled mission')
        if not 0 <= SCHEDULED_HOUR <= 23 or not 0 <= SCHEDULED_MINUTE <= 59:
            raise ValueError('SCHEDULED_HOUR must be 0-23 and SCHEDULED_MINUTE must be 0-59')

        super().__init__('mission_scheduled', namespace=namespace)
        self._mission_ac = ActionClient(self, ExecuteMission, 'autonomy/mission')
        self._mission_active = False
        self._next_run = self._next_scheduled_time(datetime.now())
        self._schedule_timer = self.create_timer(
            1.0, self.check_schedule, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'[{LOGGING_NAME}] Next mission scheduled for {self._next_run} local time')

    def _next_scheduled_time(self, now):
        next_run = now.replace(hour=SCHEDULED_HOUR, minute=SCHEDULED_MINUTE, second=0, microsecond=0)
        if next_run <= now:
            next_run += timedelta(days=1)
        return next_run

    def check_schedule(self):
        now = datetime.now()
        if now < self._next_run:
            return

        scheduled_run = self._next_run
        self._next_run = self._next_scheduled_time(now)
        if scheduled_run.date() != now.date():
            self.get_logger().warning(f'[{LOGGING_NAME}] Missed scheduled run at {scheduled_run}; skipping')
        elif self._mission_active:
            self.get_logger().warning(f'[{LOGGING_NAME}] Previous mission is still active; skipping scheduled run')
        elif not self._mission_ac.server_is_ready():
            self.get_logger().error(f'[{LOGGING_NAME}] autonomy/mission action server not available; skipping scheduled run')
        else:
            goal = ExecuteMission.Goal()
            goal.mission_uuid = MISSION_ID
            goal.map_uuid = MAP_ID
            self._mission_active = True
            self.get_logger().info(f'[{LOGGING_NAME}] Sending scheduled mission')
            self._send_goal_future = self._mission_ac.send_goal_async(
                goal, feedback_callback=self.mission_feedback_cb)
            self._send_goal_future.add_done_callback(self.mission_goal_response_cb)

        self.get_logger().info(f'[{LOGGING_NAME}] Next mission scheduled for {self._next_run} local time')

    def mission_goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._mission_active = False
            self.get_logger().error(f'[{LOGGING_NAME}] Mission goal rejected')
            return

        self.get_logger().info(f'[{LOGGING_NAME}] Mission goal accepted')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.mission_get_result_cb)

    def mission_feedback_cb(self, feedback_msg):
        self.get_logger().info(
            f'[{LOGGING_NAME}] Mission has been running for: {feedback_msg.feedback.elapsed_time:.2f}s',
            throttle_duration_sec=60)

    def mission_get_result_cb(self, future):
        response = future.result()
        self._mission_active = False
        if response.status == GoalStatus.STATUS_SUCCEEDED and response.result.success:
            self.get_logger().info(f'[{LOGGING_NAME}] Mission completed')
        else:
            self.get_logger().error(
                f'[{LOGGING_NAME}] Mission failed (status {response.status}): '
                f'{response.result.message} {response.result.error_msg}')


def main(args=None):
    rclpy.init(args=args)
    mission = None
    try:
        robot_config = read_yaml(ROBOT_CONFIG_PATH)
        namespace = robot_config['system']['ros2']['namespace']
        mission = MissionScheduled(namespace)
        rclpy.spin(mission)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if mission is not None:
            mission.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
