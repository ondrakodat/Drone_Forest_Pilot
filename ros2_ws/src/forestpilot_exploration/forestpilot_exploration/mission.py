"""Exploration state transitions, independent of ROS executors."""

from forestpilot_interfaces.msg import MissionStatus as State

TRANSITIONS = {
    State.IDLE: {State.INITIALIZING},
    State.INITIALIZING: {State.EXPLORING},
    State.EXPLORING: {State.TARGET_SELECTED, State.COMPLETED},
    State.TARGET_SELECTED: {State.NAVIGATING, State.REPLANNING},
    State.NAVIGATING: {State.EXPLORING, State.REPLANNING},
    State.REPLANNING: {State.EXPLORING, State.TARGET_SELECTED},
    State.PAUSED: {State.INITIALIZING, State.FAILED, State.ABORTED},
    State.COMPLETED: {State.IDLE},
    State.FAILED: {State.IDLE},
    State.ABORTED: {State.IDLE},
}
ACTIVE = {State.INITIALIZING, State.EXPLORING, State.TARGET_SELECTED, State.NAVIGATING, State.REPLANNING}


class Mission:
    def __init__(self):
        self.state = State.IDLE
        self.target_id = 0

    def transition(self, state, *, target_id=None):
        allowed = TRANSITIONS[self.state]
        if self.state in ACTIVE:
            allowed = allowed | {State.PAUSED, State.FAILED, State.ABORTED}
        if state not in allowed:
            raise ValueError(f"unsupported mission transition {self.state} -> {state}")

        if state == State.TARGET_SELECTED:
            if target_id is None or not 0 < target_id < 2**64:
                raise ValueError("target selection requires a nonzero target ID")
            self.target_id = target_id
        elif state != State.NAVIGATING:
            self.target_id = 0
        self.state = state
