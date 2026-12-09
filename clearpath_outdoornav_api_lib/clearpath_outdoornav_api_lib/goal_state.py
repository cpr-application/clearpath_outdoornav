#!/usr/bin/python3

from action_msgs.msg import GoalStatus


class GoalState:
    IDLE = 'idle'
    PENDING = 'pending'
    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    CANCELLED = 'cancelled'
    FAILED = 'failed'


def get_goal_state(status: int, success: bool) -> str:
    if status == GoalStatus.STATUS_SUCCEEDED and success:
        return GoalState.SUCCEEDED
    if status == GoalStatus.STATUS_CANCELED:
        return GoalState.CANCELLED
    return GoalState.FAILED
