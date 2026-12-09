#!/usr/bin/env python3
"""
Run a mission and return to the dock when the battery is low.

This example starts the mission defined by MISSION_ID and MAP_ID. When the
battery charge drops to RETURN_TO_DOCK_BATTERY_THRESHOLD, it cancels the
mission, records the goal the robot was driving to, and sends the robot to
DOCK_NAME. Once the battery reaches RESUME_MISSION_BATTERY_THRESHOLD, the robot
undocks and resumes the mission from that goal without rerunning the mission's
start tasks. If no goal was active yet, the mission restarts from the beginning.

The example exits when the mission completes. If the mission completes while
the return to dock is being requested, the robot docks before the example exits.
It also exits if the battery is too low to start the mission or if a mission,
dock, or undock goal fails.
"""
import math

from clearpath_config.common.utils.yaml import read_yaml
from clearpath_outdoornav_api_lib.battery_monitor import BatteryMonitor
from clearpath_outdoornav_api_lib.dock_executor import DockExecutor
from clearpath_outdoornav_api_lib.goal_state import GoalState
from clearpath_outdoornav_api_lib.mission_executor import MissionExecutor
from clearpath_outdoornav_api_lib.mission_monitor import MissionMonitor
from clearpath_outdoornav_api_lib.return_to_dock_state import ReturnToDockState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

LOGGING_NAME = 'MissionWithReturnToDock'

ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: Enter your mission uuid, map uuid, dock name and battery thresholds
MISSION_ID = ''
MAP_ID = ''
DOCK_NAME = ''
RETURN_TO_DOCK_BATTERY_THRESHOLD = 20  # [%]
RESUME_MISSION_BATTERY_THRESHOLD = 95  # [%]


class MissionWithReturnToDock(Node):

    def __init__(self, namespace):
        if not MISSION_ID or not MAP_ID or not DOCK_NAME:
            raise ValueError('Set MISSION_ID, MAP_ID and DOCK_NAME before running the example')
        if not 0 <= RETURN_TO_DOCK_BATTERY_THRESHOLD < RESUME_MISSION_BATTERY_THRESHOLD <= 100:
            raise ValueError('Battery thresholds must satisfy 0 <= return threshold < resume threshold <= 100')

        super().__init__('mission_w_return_to_dock', namespace=namespace)

        self._state = ReturnToDockState.STARTING_MISSION
        self._return_to_dock_requested = False
        self._resume_goal_id = ''

        # initialize battery monitor
        self._battery_monitor = BatteryMonitor(self)

        # initialize mission monitor
        self._mission_monitor = MissionMonitor(self)
        self._mission_monitor.set_mission_running_id(MISSION_ID)

        # initialize mission and dock executors
        self._mission_executor = MissionExecutor(self)
        self._dock_executor = DockExecutor(self)

        # initialize monitor timer
        self._monitor_timer = self.create_timer(1, self.update_monitors)

    def update_monitors(self):
        if not self._battery_monitor.has_battery_state():
            self.get_logger().info(f'[{LOGGING_NAME}] Waiting for battery state', throttle_duration_sec=10.0)
            return

        battery_charge = self._battery_monitor.get_battery_percentage() * 100
        if math.isnan(battery_charge):
            self.get_logger().warning(f'[{LOGGING_NAME}] Battery charge is unknown', throttle_duration_sec=10.0)
            return

        if self._state == ReturnToDockState.STARTING_MISSION:
            self.start_mission(battery_charge)
        elif self._state == ReturnToDockState.RUNNING_MISSION:
            self.update_mission(battery_charge)
        elif self._state == ReturnToDockState.STARTING_DOCK:
            if self._dock_executor.send_map_dock_goal(DOCK_NAME, MAP_ID):
                self._state = ReturnToDockState.DOCKING
        elif self._state == ReturnToDockState.DOCKING:
            self.update_dock()
        elif self._state == ReturnToDockState.CHARGING and battery_charge >= RESUME_MISSION_BATTERY_THRESHOLD:
            if self._dock_executor.send_undock_goal(DOCK_NAME):
                self._state = ReturnToDockState.UNDOCKING
        elif self._state == ReturnToDockState.UNDOCKING:
            self.update_undock()

        if rclpy.ok():
            self.get_logger().info(
                f'[{LOGGING_NAME}] State: {self._state}, Battery Charge (%): {battery_charge:.1f}',
                throttle_duration_sec=10.0)

    def start_mission(self, battery_charge):
        if battery_charge <= RETURN_TO_DOCK_BATTERY_THRESHOLD:
            self.get_logger().error(f'[{LOGGING_NAME}] Battery charge ({battery_charge:.1f}%) is too low to start the mission')
            self.shutdown()
            return

        if self._resume_goal_id:
            self.get_logger().info(f'[{LOGGING_NAME}] Resuming mission from goal {self._resume_goal_id}')
            mission_sent = self._mission_executor.send_mission_from_goal_goal(
                MISSION_ID, MAP_ID, self._resume_goal_id, run_on_start_tasks=False)
        else:
            self.get_logger().info(f'[{LOGGING_NAME}] Starting mission')
            mission_sent = self._mission_executor.send_mission_goal(MISSION_ID, MAP_ID)

        if mission_sent:
            self._return_to_dock_requested = False
            self._state = ReturnToDockState.RUNNING_MISSION

    def update_mission(self, battery_charge):
        mission_state = self._mission_executor.get_mission_state()

        if mission_state == GoalState.SUCCEEDED:
            if self._return_to_dock_requested:
                self.get_logger().info(f'[{LOGGING_NAME}] Mission completed, returning to dock')
                self._state = ReturnToDockState.STARTING_DOCK
            else:
                self.get_logger().info(f'[{LOGGING_NAME}] Mission completed!')
                self.shutdown()
        elif mission_state == GoalState.CANCELLED and self._return_to_dock_requested:
            self._state = ReturnToDockState.STARTING_DOCK
        elif mission_state in (GoalState.CANCELLED, GoalState.FAILED):
            self.get_logger().error(f'[{LOGGING_NAME}] Mission {mission_state}')
            self.shutdown()
        elif mission_state == GoalState.RUNNING and battery_charge <= RETURN_TO_DOCK_BATTERY_THRESHOLD:
            if not self._return_to_dock_requested:
                self._return_to_dock_requested = True
                self._resume_goal_id = self._mission_monitor.get_current_goal_id()
                self.get_logger().warning(
                    f'[{LOGGING_NAME}] Battery charge ({battery_charge:.1f}%) is at or below '
                    f'{RETURN_TO_DOCK_BATTERY_THRESHOLD}%, cancelling mission and returning to dock')
            self._mission_executor.cancel_mission()

    def update_dock(self):
        dock_state = self._dock_executor.get_map_dock_state()

        if dock_state == GoalState.SUCCEEDED and self._mission_executor.get_mission_state() == GoalState.SUCCEEDED:
            self.get_logger().info(f'[{LOGGING_NAME}] Mission completed and robot docked!')
            self.shutdown()
        elif dock_state == GoalState.SUCCEEDED:
            self.get_logger().info(
                f'[{LOGGING_NAME}] Robot docked, charging to {RESUME_MISSION_BATTERY_THRESHOLD}% before resuming mission')
            self._state = ReturnToDockState.CHARGING
        elif dock_state in (GoalState.CANCELLED, GoalState.FAILED):
            self.get_logger().error(f'[{LOGGING_NAME}] Return to dock {dock_state}')
            self.shutdown()

    def update_undock(self):
        undock_state = self._dock_executor.get_undock_state()

        if undock_state == GoalState.SUCCEEDED:
            self._state = ReturnToDockState.STARTING_MISSION
        elif undock_state in (GoalState.CANCELLED, GoalState.FAILED):
            self.get_logger().error(f'[{LOGGING_NAME}] Undock {undock_state}')
            self.shutdown()

    def shutdown(self):
        if rclpy.ok():
            self._monitor_timer.cancel()
            self.destroy_node()
            rclpy.shutdown()


def main(args=None):
    try:
        rclpy.init(args=args)
        robot_config = read_yaml(ROBOT_CONFIG_PATH)
        namespace = robot_config['system']['ros2']['namespace']

        mission = MissionWithReturnToDock(namespace)

        rclpy.spin(mission)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
