#!/usr/bin/env python3
"""
Run a mission while selected cameras and the logger are recording.

This example uses the robot's default recording tasks, selected by task name in
RECORDERS. Set "enabled" to choose which cameras and loggers run during the
mission. For each enabled recorder, the example:

1. Adds its start task to the beginning of the mission's on-start tasks and its
   stop task to the end of the mission's on-stop tasks, so the recording covers
   the whole mission, including the mission's own start and stop tasks.
   Recorders are stopped in the reverse order they were started, so the first
   recorder in RECORDERS (the logger by default) runs the longest.
2. Runs the mission selected by MISSION_ID and MAP_ID.
3. Restores the mission's original on-start and on-stop tasks, so the change only
   applies to this run.

The robot only runs on-stop tasks when the mission completes. If the mission
fails or is cancelled, the example runs the enabled stop tasks itself so no
recording is left running. Press Ctrl+C to cancel the mission; the example then
stops the recordings and restores the mission before exiting.

If a recording fails to start, the mission stops before the robot drives,
because the default start tasks don't allow failures.

Task names must match the tasks on the robot exactly. The default tasks are
listed in the robot's task list (for example in the OutdoorNav UI). Remove or
rename entries to match the cameras on your robot.
"""
from clearpath_config.common.utils.yaml import read_yaml
from clearpath_outdoornav_api_lib.goal_state import GoalState
from clearpath_outdoornav_api_lib.mission_executor import MissionExecutor
from clearpath_outdoornav_api_lib.mission_manager_client import MissionManagerClient
from clearpath_outdoornav_api_lib.task_client import TaskClient
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

LOGGING_NAME = 'MissionWithRecording'

ROBOT_CONFIG_PATH = '/etc/clearpath/robot.yaml'

# TODO: Enter your mission and map uuids
MISSION_ID = ''
MAP_ID = ''

# TODO: Enable the recorders to run during the mission
RECORDERS = {
    'Logger': {'enabled': True, 'start_task': 'Start Logging', 'stop_task': 'Stop Logging'},
    'Front Camera': {'enabled': True, 'start_task': 'Start Recording (Front Oak)', 'stop_task': 'Stop Recording (Front Oak)'},
    'Rear Camera': {'enabled': False, 'start_task': 'Start Recording (Rear Oak)', 'stop_task': 'Stop Recording (Rear Oak)'},
    'PTZ Camera': {'enabled': False, 'start_task': 'Start Recording (Axis Q62)', 'stop_task': 'Stop Recording (Axis Q62)'},
}


class MissionWithRecording(Node):

    def __init__(self, namespace):
        if not MISSION_ID or not MAP_ID:
            raise ValueError('Set MISSION_ID and MAP_ID before running the example')
        self._recorders = {name: recorder for name, recorder in RECORDERS.items() if recorder['enabled']}
        if not self._recorders:
            raise ValueError('Enable at least one recorder in RECORDERS')

        super().__init__('mission_w_recording', namespace=namespace)

        self._mission_manager = MissionManagerClient(self)
        self._task_client = TaskClient(self)
        # Keep the node running after a failed mission so recordings can be stopped and the mission restored.
        self._mission_executor = MissionExecutor(self, shutdown_on_failure=False)

    def run(self) -> bool:
        recorder_tasks = self.get_recorder_tasks()
        if recorder_tasks is None:
            return False
        start_tasks = [start_task for start_task, _ in recorder_tasks]
        stop_tasks = [stop_task for _, stop_task in recorder_tasks]

        mission = self._mission_manager.get_mission(MISSION_ID)
        if mission is None:
            return False

        original_start_ids = [task.uuid for task in mission.on_start]
        original_stop_ids = [task.uuid for task in mission.on_stop]
        on_start_ids = [task.uuid for task in start_tasks if task.uuid not in original_start_ids] + original_start_ids
        on_stop_ids = original_stop_ids + [task.uuid for task in reversed(stop_tasks) if task.uuid not in original_stop_ids]
        if not self._mission_manager.set_mission_tasks(mission, on_start_ids, on_stop_ids):
            return False
        self.get_logger().info(f'[{LOGGING_NAME}] Added recording tasks for: {", ".join(self._recorders)}')

        mission_state = GoalState.FAILED
        try:
            mission_state = self.run_mission()
        finally:
            if mission_state != GoalState.SUCCEEDED:
                self.stop_recordings(stop_tasks)
            restored = self._mission_manager.set_mission_tasks(mission, original_start_ids, original_stop_ids)
            if restored:
                self.get_logger().info(f'[{LOGGING_NAME}] Restored the mission\'s original on-start and on-stop tasks')
            else:
                self.get_logger().error(
                    f'[{LOGGING_NAME}] Failed to restore the mission\'s original on-start and on-stop tasks; '
                    'remove the recording tasks from the mission manually')

        if mission_state == GoalState.SUCCEEDED:
            self.get_logger().info(f'[{LOGGING_NAME}] Mission completed and recordings stopped!')
        else:
            self.get_logger().error(f'[{LOGGING_NAME}] Mission {mission_state}')
        return mission_state == GoalState.SUCCEEDED and restored

    def get_recorder_tasks(self):
        tasks = self._mission_manager.get_all_tasks()
        if tasks is None:
            return None

        recorder_tasks = []
        for recorder in self._recorders.values():
            start_task = self._mission_manager.find_task(tasks, recorder['start_task'])
            stop_task = self._mission_manager.find_task(tasks, recorder['stop_task'])
            if start_task is None or stop_task is None:
                return None
            recorder_tasks.append((start_task, stop_task))
        return recorder_tasks

    def run_mission(self):
        if not self._mission_executor.send_mission_goal(MISSION_ID, MAP_ID):
            return GoalState.FAILED

        cancel_requested = False
        while True:
            try:
                rclpy.spin_once(self, timeout_sec=1.0)
            except KeyboardInterrupt:
                if not cancel_requested:
                    self.get_logger().warning(f'[{LOGGING_NAME}] Cancelling mission')
                cancel_requested = True

            mission_state = self._mission_executor.get_mission_state()
            if mission_state not in (GoalState.PENDING, GoalState.RUNNING):
                return mission_state
            if cancel_requested:
                self._mission_executor.cancel_mission()

    def stop_recordings(self, stop_tasks):
        self.get_logger().info(f'[{LOGGING_NAME}] Stopping recordings')
        for task in reversed(stop_tasks):
            if not self._task_client.execute_task(task):
                self.get_logger().warning(
                    f'[{LOGGING_NAME}] Could not run "{task.name}"; the recording may not have started')


def main(args=None):
    # Handle Ctrl+C in the example so the mission can be cancelled and cleaned up before ROS shuts down.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    robot_config = read_yaml(ROBOT_CONFIG_PATH)
    namespace = robot_config['system']['ros2']['namespace']

    mission_w_recording = MissionWithRecording(namespace)
    success = mission_w_recording.run()

    mission_w_recording.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
