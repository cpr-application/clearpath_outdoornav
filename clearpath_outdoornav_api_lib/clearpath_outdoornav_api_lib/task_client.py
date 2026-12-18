#!/usr/bin/python3

from clearpath_outdoornav_api_lib.service_utils import call_service
from clearpath_task_msgs.srv import ExecuteTask
from rclpy.node import Node

LOGGING_NAME = 'TaskClient'


class TaskClient:

    def __init__(self, node: Node, namespace: str = ''):
        self.node = node
        execute_srv = f'/{namespace}/autonomy/task/execute_srv' if namespace else 'autonomy/task/execute_srv'
        self._execute_task_client = self.node.create_client(ExecuteTask, execute_srv)

    def execute_task(self, task) -> bool:
        # The service returns once the task finishes, so wait a little longer than the task's own timeout.
        response = call_service(
            self.node, self._execute_task_client, ExecuteTask.Request(task_id=task.uuid), task.timeout + 10.0, LOGGING_NAME)
        if response is None:
            return False
        if not response.success:
            self.node.get_logger().error(f'[{LOGGING_NAME}] Task "{task.name}" failed: {response.message}')
            return False
        self.node.get_logger().info(f'[{LOGGING_NAME}] Task "{task.name}" completed')
        return True
